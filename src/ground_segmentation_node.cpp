#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <CSF.h>
#include <vector>

// ── helper: تبدیل و publish در یک خط ─────────────────────────────────────────
static void publish_cloud(
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const std_msgs::msg::Header& header)
{
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header = header;
    pub->publish(msg);
}

class CSFGroundSegmentationNode : public rclcpp::Node
{
public:
    CSFGroundSegmentationNode() : Node("csf_ground_segmentation_node")
    {
        // ── پارامترها ─────────────────────────────────────────────────────────
        this->declare_parameter("input_topic", "/camera/camera/depth/color/points");
        this->declare_parameter("cloth_resolution", 0.3);
        this->declare_parameter("rigidness", 3);
        this->declare_parameter("time_step", 0.65);
        this->declare_parameter("iterations", 500);
        this->declare_parameter("use_voxel_filter", true);
        this->declare_parameter("voxel_size", 0.05);

        std::string input_topic = this->get_parameter("input_topic").as_string();

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic, 10,
            std::bind(&CSFGroundSegmentationNode::cloud_callback, this, std::placeholders::_1));

        // ── publishers: یک topic برای هر مرحله ───────────────────────────────
        // مرحله ۱: بعد از حذف NaN
        pub_stage1_nan_removed_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage1_nan_removed",  10);
        // مرحله ۲: بعد از Voxel Grid
        pub_stage2_voxel_        = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2_voxel",        10);
        // مرحله ۳: بعد از PassThrough
        pub_stage3_passthrough_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage3_passthrough",  10);
        // مرحله ۴: خروجی CSF → زمین
        pub_stage4_csf_ground_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_ground",   10);
        // مرحله ۴: خروجی CSF → غیر زمین
        pub_stage4_csf_nonground_= this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_nonground",10);
        // مرحله ۵: بعد از RANSAC اول روی plane
        pub_stage5_ransac_ground_= this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage5_ransac_ground",10);
        pub_stage5_ransac_obst_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage5_ransac_obst",  10);
        // مرحله ۶: بعد از RANSAC دوم روی obstacles
        pub_stage6_final_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage6_final_ground", 10);
        pub_stage6_final_obst_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage6_final_obst",   10);

        RCLCPP_INFO(this->get_logger(), "CSF Ground Segmentation Node Started.");
        RCLCPP_INFO(this->get_logger(), "Debug topics:");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage1_nan_removed");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage2_voxel");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage3_passthrough");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage4_csf_ground  | stage4_csf_nonground");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage5_ransac_ground | stage5_ransac_obst");
        RCLCPP_INFO(this->get_logger(), "  /debug/stage6_final_ground  | stage6_final_obst");
    }

private:
    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        const auto& hdr = msg->header;

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۱: تبدیل + حذف NaN
        // ═══════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

        if (cloud->empty()) { RCLCPP_WARN(this->get_logger(), "Stage1: empty cloud!"); return; }

        publish_cloud(pub_stage1_nan_removed_, cloud, hdr);   // ◄ STAGE 1
        RCLCPP_INFO(this->get_logger(), "[S1] NaN removed: %zu pts", cloud->size());

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۲: Voxel Grid
        // ═══════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
        if (this->get_parameter("use_voxel_filter").as_bool()) {
            double vs = this->get_parameter("voxel_size").as_double();
            pcl::VoxelGrid<pcl::PointXYZ> vg;
            vg.setInputCloud(cloud);
            vg.setLeafSize(vs, vs, vs);
            vg.filter(*cloud_filtered);
        } else {
            cloud_filtered = cloud;
        }

        publish_cloud(pub_stage2_voxel_, cloud_filtered, hdr);   // ◄ STAGE 2
        RCLCPP_INFO(this->get_logger(), "[S2] Voxel:      %zu pts", cloud_filtered->size());

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۳: PassThrough
        // ═══════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_range(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud_filtered);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(-1.0, 6.0);
        pass.filter(*cloud_range);
        cloud_filtered = cloud_range;

        if (cloud_filtered->empty()) { RCLCPP_WARN(this->get_logger(), "Stage3: empty after passthrough!"); return; }

        publish_cloud(pub_stage3_passthrough_, cloud_filtered, hdr);   // ◄ STAGE 3
        RCLCPP_INFO(this->get_logger(), "[S3] PassThrough: %zu pts", cloud_filtered->size());

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۴: CSF
        // ═══════════════════════════════════════════════════════════════════════
        std::vector<csf::Point> csf_points;
        csf_points.reserve(cloud_filtered->size());
        for (const auto& p : cloud_filtered->points)
            csf_points.push_back(csf::Point(p.x, -p.y, p.z));

        CSF csf;
        csf.setPointCloud(csf_points);
        csf.params.bSloopSmooth     = false;
        csf.params.cloth_resolution = this->get_parameter("cloth_resolution").as_double();
        csf.params.rigidness        = this->get_parameter("rigidness").as_int();
        csf.params.time_step        = this->get_parameter("time_step").as_double();
        csf.params.interations      = this->get_parameter("iterations").as_int();

        std::vector<int> ground_indices, non_ground_indices;
        csf.do_filtering(ground_indices, non_ground_indices, true);

        if (ground_indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "[S4] CSF: no ground found!");
            return;
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr csf_nonground(new pcl::PointCloud<pcl::PointXYZ>);

        cloud_roi->reserve(ground_indices.size());
        for (int idx : ground_indices)
            cloud_roi->push_back(cloud_filtered->points[idx]);

        csf_nonground->reserve(non_ground_indices.size());
        for (int idx : non_ground_indices)
            csf_nonground->push_back(cloud_filtered->points[idx]);

        publish_cloud(pub_stage4_csf_ground_,    cloud_roi,    hdr);   // ◄ STAGE 4a
        publish_cloud(pub_stage4_csf_nonground_, csf_nonground, hdr);  // ◄ STAGE 4b
        RCLCPP_INFO(this->get_logger(), "[S4] CSF ground: %zu | non-ground: %zu",
                    cloud_roi->size(), csf_nonground->size());

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۵: RANSAC اول روی خروجی CSF (cloud_roi)
        // ═══════════════════════════════════════════════════════════════════════
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices::Ptr      inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);

        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.03);
        seg.setMaxIterations(1000);
        seg.setAxis(Eigen::Vector3f(0.0f, 1.0f, 0.0f));
        seg.setEpsAngle(35.0f * M_PI / 180.0f);
        seg.setInputCloud(cloud_roi);
        seg.segment(*inliers, *coeffs);

        if (inliers->indices.empty() || coeffs->values.size() < 4) {
            RCLCPP_WARN(this->get_logger(), "[S5] RANSAC: plane not found!");
            return;
        }

        float a = coeffs->values[0], b = coeffs->values[1];
        float c = coeffs->values[2], d = coeffs->values[3];
        float norm_val = std::sqrt(a*a + b*b + c*c);

        pcl::PointCloud<pcl::PointXYZ>::Ptr ground(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle(new pcl::PointCloud<pcl::PointXYZ>);

        for (const auto& pt : cloud_filtered->points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
            float dist = std::abs(a*pt.x + b*pt.y + c*pt.z + d) / norm_val;
            (dist < 0.04f ? ground : obstacle)->push_back(pt);
        }

        publish_cloud(pub_stage5_ransac_ground_, ground,   hdr);   // ◄ STAGE 5a
        publish_cloud(pub_stage5_ransac_obst_,   obstacle, hdr);   // ◄ STAGE 5b
        RCLCPP_INFO(this->get_logger(), "[S5] RANSAC1 ground: %zu | obstacle: %zu",
                    ground->size(), obstacle->size());

        // ═══════════════════════════════════════════════════════════════════════
        // مرحله ۶: RANSAC دوم روی obstacles برای بازیابی زمین از دست رفته
        // ═══════════════════════════════════════════════════════════════════════
        pcl::SACSegmentation<pcl::PointXYZ> seg2;
        pcl::PointIndices::Ptr      inliers_obs(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coef_obs(new pcl::ModelCoefficients);

        seg2.setOptimizeCoefficients(true);
        seg2.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
        seg2.setMethodType(pcl::SAC_RANSAC);
        seg2.setMaxIterations(1000);
        seg2.setDistanceThreshold(0.03);
        seg2.setAxis(Eigen::Vector3f(0.0f, 1.0f, 0.0f));
        seg2.setEpsAngle(30.0f * M_PI / 180.0f);
        seg2.setInputCloud(obstacle);
        seg2.segment(*inliers_obs, *coef_obs);

        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_in_obstacle(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr true_obstacle(new pcl::PointCloud<pcl::PointXYZ>);

        if (!inliers_obs->indices.empty()) {
            pcl::ExtractIndices<pcl::PointXYZ> extract2;
            extract2.setInputCloud(obstacle);
            extract2.setIndices(inliers_obs);
            extract2.setNegative(false); extract2.filter(*ground_in_obstacle);
            extract2.setNegative(true);  extract2.filter(*true_obstacle);
            RCLCPP_INFO(this->get_logger(), "[S6] RANSAC2 recovered ground: %zu",
                        ground_in_obstacle->size());
        } else {
            *true_obstacle = *obstacle;
        }

        *ground += *ground_in_obstacle;

        publish_cloud(pub_stage6_final_ground_, ground,        hdr);   // ◄ STAGE 6a
        publish_cloud(pub_stage6_final_obst_,   true_obstacle, hdr);   // ◄ STAGE 6b
        RCLCPP_INFO(this->get_logger(), "[S6] Final ground: %zu | obstacles: %zu",
                    ground->size(), true_obstacle->size());
    }

    // ── Subscription ──────────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;

    // ── Debug publishers ──────────────────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage1_nan_removed_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2_voxel_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage3_passthrough_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage4_csf_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage4_csf_nonground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage5_ransac_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage5_ransac_obst_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage6_final_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage6_final_obst_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CSFGroundSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}