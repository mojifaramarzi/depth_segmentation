// ═══════════════════════════════════════════════════════════════════════════════
//  GPF Ground Segmentation - Version 2.1 (Fixed Thin Layer Issue)
// ═══════════════════════════════════════════════════════════════════════════════

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>
#include <Eigen/Dense>

static void publish_cloud(
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& pub,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
    const std_msgs::msg::Header& hdr)
{
    if (pub->get_subscription_count() == 0) return;
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*cloud, out);
    out.header = hdr;
    pub->publish(out);
}

struct GPFResult {
    pcl::PointCloud<pcl::PointXYZ>::Ptr ground;
    pcl::PointCloud<pcl::PointXYZ>::Ptr non_ground;
};

class GroundPlaneFitter {
public:
    int   num_iter        = 5;
    int   num_lpr         = 60;    // افزایش برای پایداری بیشتر
    float th_seeds        = 0.5f;
    float th_dist         = 0.30f; // تحمل نویز زیر زمین
    float th_dist_upper   = 0.12f; // رفع لایه نازک چسبیده به زمین (افزایش یافته)
    int   num_bins_z      = 10;   // افزایش تعداد قطعات عمقی
    float max_slope_deg   = 20.0f;

    GPFResult segment(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
        GPFResult r;
        r.ground = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        r.non_ground = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        
        if (cloud->empty()) return r;

        pcl::PointXYZ min_p, max_p;
        pcl::getMinMax3D(*cloud, min_p, max_p);
        float bw = (max_p.z - min_p.z) / (float)num_bins_z;

        for (int b = 0; b < num_bins_z; ++b) {
            float zlo = min_p.z + b * bw;
            float zhi = (b == num_bins_z - 1) ? max_p.z + 0.05f : zlo + bw;

            auto bin = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            for (const auto& p : cloud->points) {
                if (p.z >= zlo && p.z < zhi) bin->push_back(p);
            }

            if ((int)bin->size() < num_lpr) {
                *r.non_ground += *bin;
                continue;
            }

            // انتخاب Seedها با مرتب‌سازی بخشی
            std::vector<int> idx(bin->size());
            std::iota(idx.begin(), idx.end(), 0);
            std::partial_sort(idx.begin(), idx.begin() + num_lpr, idx.end(),
                [&](int a, int b_){ return bin->points[a].y > bin->points[b_].y; });

            float lpr_y = 0;
            for(int i=0; i<num_lpr; ++i) lpr_y += bin->points[idx[i]].y;
            lpr_y /= num_lpr;

            auto seeds = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            for (const auto& p : bin->points) {
                if (p.y >= lpr_y - th_seeds) seeds->push_back(p);
            }

            Eigen::Vector4f plane;
            bool valid = false;
            auto cur_cloud = seeds;

            for (int it = 0; it < num_iter; ++it) {
                Eigen::Vector4f centroid;
                pcl::compute3DCentroid(*cur_cloud, centroid);
                
                // ترفند: مرکز ثقل را کمی به سمت بالا (Y کمتر) جابجا می‌کنیم 
                // تا صفحه برازش شده نویزهای مثبت را بهتر پوشش دهد
                centroid[1] -= 0.01f; 

                Eigen::Matrix3f covariance;
                pcl::computeCovarianceMatrix(*cur_cloud, centroid, covariance);

                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(covariance);
                Eigen::Vector3f n = solver.eigenvectors().col(0); 
                if (n.y() < 0) n = -n;

                float slope = std::acos(std::clamp(std::abs(n.y()), 0.0f, 1.0f)) * 180.f/M_PI;
                if (slope > max_slope_deg) break;

                float d = -n.dot(centroid.head<3>());
                plane << n.x(), n.y(), n.z(), d;
                valid = true;

                if (it < num_iter - 1) {
                    auto next_seeds = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
                    for (const auto& p : bin->points) {
                        float dist = std::abs(n.dot(p.getVector3fMap()) + d);
                        if (dist < th_dist) next_seeds->push_back(p);
                    }
                    if (next_seeds->size() < 3) break;
                    cur_cloud = next_seeds;
                }
            }

            if (valid) {
                Eigen::Vector3f normal = plane.head<3>();
                float d_val = plane[3];

                for (const auto& p : bin->points) {
                    float sd = normal.dot(p.getVector3fMap()) + d_val;
                    
                    // منطق Signed Distance بهبود یافته
                    // sd > 0 : نقطه زیر صفحه (نویز زمین)
                    // sd < 0 : نقطه بالای صفحه (مانع احتمالی)
                    if (sd < th_dist && sd > -th_dist_upper)
                        r.ground->push_back(p);
                    else
                        r.non_ground->push_back(p);
                }
            } else {
                *r.non_ground += *bin;
            }
        }
        return r;
    }
};

class GPFGroundSegmentationNode : public rclcpp::Node {
public:
    GPFGroundSegmentationNode() : Node("gpf_ground_segmentation_node") {
        this->declare_parameter("input_topic", "/camera/camera/depth/color/points");
        this->declare_parameter("voxel_size", 0.04);
        this->declare_parameter("gpf_th_dist", 0.35);
        this->declare_parameter("gpf_th_dist_upper", 0.12);
        this->declare_parameter("gpf_num_bins_z", 10);

        auto topic = this->get_parameter("input_topic").as_string();
        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            topic, 10, std::bind(&GPFGroundSegmentationNode::callback, this, std::placeholders::_1));

        pub_ground_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground", 10);
        pub_obstacle_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacles", 10);
    }

private:
    void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        pcl::fromROSMsg(*msg, *cloud);
        if (cloud->empty()) return;

        // Voxel Grid
        float vs = this->get_parameter("voxel_size").as_double();
        pcl::VoxelGrid<pcl::PointXYZ> vg;
        vg.setInputCloud(cloud);
        vg.setLeafSize(vs, vs, vs);
        auto voxelized = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        vg.filter(*voxelized);

        // GPF Setup
        GroundPlaneFitter gpf;
        gpf.th_dist = this->get_parameter("gpf_th_dist").as_double();
        gpf.th_dist_upper = this->get_parameter("gpf_th_dist_upper").as_double();
        gpf.num_bins_z = this->get_parameter("gpf_num_bins_z").as_int();

        auto res = gpf.segment(voxelized);
        
        publish_cloud(pub_ground_, res.ground, msg->header);
        publish_cloud(pub_obstacle_, res.non_ground, msg->header);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_, pub_obstacle_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GPFGroundSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}