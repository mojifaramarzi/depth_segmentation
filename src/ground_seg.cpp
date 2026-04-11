#include <CSF.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/radius_outlier_removal.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

// RealSense camera coordinates:
//   X -> right, Y -> down, Z -> forward(depth)
// CSF expects Z-up, so we map: (x, y, z)_csf = (x, z, -y)

using PointT = pcl::PointXYZ;

class GroundSegNode : public rclcpp::Node
{
public:
  GroundSegNode() : Node("ground_seg_realsense")
  {
    // Parameters
    declare_parameter<std::string>("input_topic", "/camera/camera/depth/color/points");
    declare_parameter<std::string>("default_frame_id", "camera_depth_optical_frame");
    declare_parameter<double>("max_depth", 4.0);
    declare_parameter<double>("ransac_dist_thr", 0.03);
    declare_parameter<double>("csf_resolution", 0.1);
    declare_parameter<double>("csf_threshold", 0.25);
    declare_parameter<double>("normal_thr", 0.80);

    get_parameter("input_topic", input_topic_);

    // SensorDataQoS is usually needed for RealSense + rosbag playback
    auto sensor_qos = rclcpp::SensorDataQoS();

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sensor_qos,
      std::bind(&GroundSegNode::callback, this, std::placeholders::_1));

    pub_ground_   = create_publisher<sensor_msgs::msg::PointCloud2>("/ground", sensor_qos);
    pub_obstacle_ = create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle", sensor_qos);

    pub_csf_g_ = create_publisher<sensor_msgs::msg::PointCloud2>("/csf/ground", sensor_qos);
    pub_csf_o_ = create_publisher<sensor_msgs::msg::PointCloud2>("/csf/obstacle", sensor_qos);
    pub_r1_g_  = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/ground", sensor_qos);
    pub_r1_o_  = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac1/obstacle", sensor_qos);
    pub_r2_g_  = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/ground", sensor_qos);
    pub_r2_o_  = create_publisher<sensor_msgs::msg::PointCloud2>("/ransac2/obstacle", sensor_qos);

    RCLCPP_INFO(get_logger(), "GroundSegNode started on topic: %s", input_topic_.c_str());
    RCLCPP_INFO(get_logger(), "Hint (rosbag): run bag with --clock and node with use_sim_time:=true");
  }

private:
  bool convertAndFilter(
    const sensor_msgs::msg::PointCloud2::SharedPtr & msg,
    std::vector<PointT> & valid_pts,
    std::vector<csf::Point> & csf_pts)
  {
    pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) {
      return false;
    }

    valid_pts.clear();
    csf_pts.clear();
    valid_pts.reserve(cloud->size());
    csf_pts.reserve(cloud->size());

    for (const auto & p : cloud->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      if (p.x == 0.0f && p.y == 0.0f && p.z == 0.0f) {
        continue;
      }

      valid_pts.push_back(p);

      csf::Point cp;
      cp.x = p.x;
      cp.y = p.z;
      cp.z = -p.y;
      csf_pts.push_back(cp);
    }

    return !csf_pts.empty();
  }

  void runCSF(
    const std::vector<PointT> & valid_pts,
    const std::vector<csf::Point> & csf_pts,
    pcl::PointCloud<PointT>::Ptr & ground_raw,
    pcl::PointCloud<PointT>::Ptr & obstacle_csf)
  {
    double cloth_res = get_parameter("csf_resolution").as_double();
    double class_thr = get_parameter("csf_threshold").as_double();

    std::vector<csf::Point> csf_pts_mutable(csf_pts);

    CSF csf;
    csf.params.cloth_resolution = cloth_res;
    csf.params.rigidness        = 2;
    csf.params.time_step        = 0.65;
    csf.params.class_threshold  = class_thr;
    csf.params.interations      = 500;
    csf.setPointCloud(csf_pts_mutable);

    std::vector<int> g_idx;
    std::vector<int> o_idx;
    csf.do_filtering(g_idx, o_idx);

    ground_raw->clear();
    obstacle_csf->clear();
    ground_raw->reserve(g_idx.size());
    obstacle_csf->reserve(o_idx.size());

    for (int i : g_idx) {
      if (i >= 0 && static_cast<size_t>(i) < valid_pts.size()) {
        ground_raw->points.push_back(valid_pts[static_cast<size_t>(i)]);
      }
    }
    for (int i : o_idx) {
      if (i >= 0 && static_cast<size_t>(i) < valid_pts.size()) {
        obstacle_csf->points.push_back(valid_pts[static_cast<size_t>(i)]);
      }
    }

    RCLCPP_INFO(get_logger(), "[CSF] ground=%zu obstacle=%zu", ground_raw->size(), obstacle_csf->size());
  }

  void applyNormalFilter(
    const pcl::PointCloud<PointT>::Ptr & ground_raw,
    pcl::PointCloud<PointT>::Ptr & ground_cloud,
    pcl::PointCloud<PointT>::Ptr & normal_obstacle)
  {
    if (ground_raw->empty()) {
      return;
    }

    const double normal_thr = get_parameter("normal_thr").as_double();

    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);

    ne.setInputCloud(ground_raw);
    ne.setSearchMethod(tree);
    ne.setKSearch(30);
    ne.compute(*normals);

    if (normals->size() != ground_raw->size()) {
      RCLCPP_WARN(get_logger(), "[NormalFilter] normals size mismatch, skipping normal filter");
      *ground_cloud += *ground_raw;
      return;
    }

    ground_cloud->clear();
    normal_obstacle->clear();
    ground_cloud->reserve(ground_raw->size());
    normal_obstacle->reserve(ground_raw->size());

    for (size_t i = 0; i < ground_raw->size(); ++i) {
      const float ny = std::fabs(normals->points[i].normal_y);
      if (std::isfinite(ny) && ny > static_cast<float>(normal_thr)) {
        ground_cloud->points.push_back(ground_raw->points[i]);
      } else {
        normal_obstacle->points.push_back(ground_raw->points[i]);
      }
    }

    RCLCPP_INFO(
      get_logger(), "[NormalFilter] ground=%zu rejected=%zu",
      ground_cloud->size(), normal_obstacle->size());
  }

  pcl::PointCloud<PointT>::Ptr voxelDownsample(const pcl::PointCloud<PointT>::Ptr & input)
  {
    pcl::PointCloud<PointT>::Ptr out(new pcl::PointCloud<PointT>);
    if (input->empty()) {
      return out;
    }

    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(input);
    vg.setLeafSize(0.03f, 0.01f, 0.03f);
    vg.filter(*out);

    RCLCPP_INFO(get_logger(), "[Voxel] %zu -> %zu", input->size(), out->size());
    return out;
  }

  void applyPassThrough(
    const pcl::PointCloud<PointT>::Ptr & input,
    pcl::PointCloud<PointT>::Ptr & filtered,
    pcl::PointCloud<PointT>::Ptr & rejected)
  {
    if (input->empty()) {
      return;
    }

    const double max_depth = get_parameter("max_depth").as_double();

    pcl::PassThrough<PointT> pass;
    pass.setInputCloud(input);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(0.1f, static_cast<float>(max_depth));

    pass.setNegative(false);
    pass.filter(*filtered);

    pass.setNegative(true);
    pass.filter(*rejected);

    RCLCPP_INFO(get_logger(), "[PassThrough] kept=%zu rejected=%zu", filtered->size(), rejected->size());
  }

  void applyRadiusOutlier(
    const pcl::PointCloud<PointT>::Ptr & input,
    pcl::PointCloud<PointT>::Ptr & clean,
    pcl::PointCloud<PointT>::Ptr & rejected)
  {
    if (input->empty()) {
      return;
    }

    pcl::RadiusOutlierRemoval<PointT> ror;
    ror.setInputCloud(input);
    ror.setRadiusSearch(0.05);
    ror.setMinNeighborsInRadius(3);

    ror.setNegative(false);
    ror.filter(*clean);

    ror.setNegative(true);
    ror.filter(*rejected);

    RCLCPP_INFO(get_logger(), "[RadiusOutlier] clean=%zu rejected=%zu", clean->size(), rejected->size());
  }

  void runRANSAC(
    const pcl::PointCloud<PointT>::Ptr & input,
    pcl::PointCloud<PointT>::Ptr & ground_out,
    pcl::PointCloud<PointT>::Ptr & obstacle_out,
    const std::string & label)
  {
    if (input->empty()) {
      return;
    }

    const double dist_thr = get_parameter("ransac_dist_thr").as_double();

    pcl::SACSegmentation<PointT> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coef(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(600);
    seg.setDistanceThreshold(static_cast<float>(dist_thr));
    seg.setAxis(Eigen::Vector3f(0.0f, 1.0f, 0.0f));
    seg.setEpsAngle(static_cast<float>(20.0 * M_PI / 180.0));
    seg.setInputCloud(input);
    seg.segment(*inliers, *coef);

    if (inliers->indices.empty() || coef->values.size() < 4) {
      RCLCPP_WARN(get_logger(), "[%s] plane not found", label.c_str());
      *obstacle_out += *input;
      return;
    }

    const float a = coef->values[0];
    const float b = coef->values[1];
    const float c = coef->values[2];
    const float d = coef->values[3];
    const float norm = std::sqrt(a * a + b * b + c * c);

    if (norm < std::numeric_limits<float>::epsilon()) {
      *obstacle_out += *input;
      return;
    }

    const float classify_thr = static_cast<float>(dist_thr) * 1.5f;

    for (const auto & p : input->points) {
      const float dist = std::fabs(a * p.x + b * p.y + c * p.z + d) / norm;
      if (dist < classify_thr) {
        ground_out->points.push_back(p);
      } else {
        obstacle_out->points.push_back(p);
      }
    }

    RCLCPP_INFO(get_logger(), "[%s] ground=%zu obstacle=%zu", label.c_str(), ground_out->size(), obstacle_out->size());
  }

  void finalizeCloudMeta(const pcl::PointCloud<PointT>::Ptr & cloud)
  {
    cloud->width = static_cast<uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = false;
  }

  void publish(
    std_msgs::msg::Header header,
    const pcl::PointCloud<PointT>::Ptr & ground,
    const pcl::PointCloud<PointT>::Ptr & obstacle,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & g_pub,
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & o_pub)
  {
    if (header.frame_id.empty()) {
      header.frame_id = get_parameter("default_frame_id").as_string();
    }

    auto toMsg = [&](const pcl::PointCloud<PointT>::Ptr & c) {
      finalizeCloudMeta(c);
      sensor_msgs::msg::PointCloud2 m;
      pcl::toROSMsg(*c, m);
      m.header = header;
      return m;
    };

    g_pub->publish(toMsg(ground));
    o_pub->publish(toMsg(obstacle));
  }

  void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::vector<PointT> valid_pts;
    std::vector<csf::Point> csf_pts;

    if (!convertAndFilter(msg, valid_pts, csf_pts)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Input cloud empty/invalid after filtering");
      return;
    }

    auto make = []() { return pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>); };

    auto ground_raw      = make();
    auto obstacle_csf    = make();
    auto ground_normal   = make();
    auto normal_obstacle = make();
    auto cloud_ds        = make();
    auto cloud_pt        = make();
    auto pt_rejected     = make();
    auto cloud_clean     = make();
    auto ror_rejected    = make();
    auto ground_r1       = make();
    auto obstacle_r1     = make();
    auto ground_r2       = make();
    auto obstacle_r2     = make();
    auto ground_final    = make();
    auto obstacle_final  = make();

    const auto hdr = msg->header;

    runCSF(valid_pts, csf_pts, ground_raw, obstacle_csf);
    publish(hdr, ground_raw, obstacle_csf, pub_csf_g_, pub_csf_o_);

    if (ground_raw->empty()) {
      *obstacle_final += *obstacle_csf;
      publish(hdr, ground_final, obstacle_final, pub_ground_, pub_obstacle_);
      return;
    }

    applyNormalFilter(ground_raw, ground_normal, normal_obstacle);
    if (ground_normal->empty()) {
      *obstacle_final += *obstacle_csf;
      *obstacle_final += *normal_obstacle;
      publish(hdr, ground_final, obstacle_final, pub_ground_, pub_obstacle_);
      return;
    }

    cloud_ds = voxelDownsample(ground_normal);
    applyPassThrough(cloud_ds, cloud_pt, pt_rejected);

    if (cloud_pt->empty()) {
      *ground_final = *ground_normal;
      *obstacle_final += *obstacle_csf;
      *obstacle_final += *normal_obstacle;
      *obstacle_final += *pt_rejected;
      publish(hdr, ground_final, obstacle_final, pub_ground_, pub_obstacle_);
      return;
    }

    applyRadiusOutlier(cloud_pt, cloud_clean, ror_rejected);

    if (cloud_clean->empty()) {
      *ground_final = *ground_normal;
      *obstacle_final += *obstacle_csf;
      *obstacle_final += *normal_obstacle;
      *obstacle_final += *pt_rejected;
      *obstacle_final += *ror_rejected;
      publish(hdr, ground_final, obstacle_final, pub_ground_, pub_obstacle_);
      return;
    }

    runRANSAC(cloud_clean, ground_r1, obstacle_r1, "RANSAC1");
    publish(hdr, ground_r1, obstacle_r1, pub_r1_g_, pub_r1_o_);

    if (!obstacle_r1->empty()) {
      runRANSAC(obstacle_r1, ground_r2, obstacle_r2, "RANSAC2");
    }
    publish(hdr, ground_r2, obstacle_r2, pub_r2_g_, pub_r2_o_);

    *ground_final += *ground_r1;
    *ground_final += *ground_r2;

    *obstacle_final += *obstacle_r2;
    *obstacle_final += *obstacle_csf;
    *obstacle_final += *normal_obstacle;
    *obstacle_final += *pt_rejected;
    *obstacle_final += *ror_rejected;

    publish(hdr, ground_final, obstacle_final, pub_ground_, pub_obstacle_);

    RCLCPP_INFO(get_logger(), "[FINAL] ground=%zu obstacle=%zu", ground_final->size(), obstacle_final->size());
  }

private:
  std::string input_topic_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_csf_g_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_csf_o_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_r1_g_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_r1_o_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_r2_g_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_r2_o_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundSegNode>());
  rclcpp::shutdown();
  return 0;
}

