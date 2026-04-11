#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

class GroundSegNode : public rclcpp::Node
{
public:
    GroundSegNode() : Node("ground_seg")
    {
        sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/camera/depth/color/points", 10,
            std::bind(&GroundSegNode::callback, this, std::placeholders::_1));

        pub_ground_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground", 10);
        pub_obstacle_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle", 10);
    }

private:
void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) return;

    // ── ۱. فقط برای پیدا کردن ground از فیلتر استفاده می‌کنیم ──
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_for_seg(new pcl::PointCloud<pcl::PointXYZ>);
    
    // VoxelGrid فقط برای سرعت segmentation
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setInputCloud(cloud);
    vg.setLeafSize(0.01f, 0.01f, 0.01f);
    vg.filter(*cloud_for_seg);

    // PassThrough فقط برای یافتن plane زمین
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(cloud_for_seg);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(0.1, 3.0);
    pass.filter(*cloud_roi);

    // ── ۲. RANSAC روی cloud_roi برای یافتن plane ──────────────
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);

    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.03);
    seg.setMaxIterations(1000);
    seg.setAxis(Eigen::Vector3f(0.0f, 1.0f, 0.0f));
    seg.setEpsAngle(15.0f * M_PI / 180.0f);
    seg.setInputCloud(cloud_roi);
    seg.segment(*inliers, *coeffs);

    if (inliers->indices.empty() || coeffs->values.size() < 4) {
        RCLCPP_WARN(this->get_logger(), "Ground not found!");
        return;
    }

    // ── ۳. معادله plane: ax + by + cz + d = 0 ─────────────────
    float a = coeffs->values[0];
    float b = coeffs->values[1];
    float c = coeffs->values[2];
    float d = coeffs->values[3];
    float norm = std::sqrt(a*a + b*b + c*c);

    // ── ۴. روی cloud کامل اعمال کن ────────────────────────────
    pcl::PointCloud<pcl::PointXYZ>::Ptr ground(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle(new pcl::PointCloud<pcl::PointXYZ>);

    for (const auto& pt : cloud->points)
    {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
            continue;

        // فاصله نقطه از plane
        float dist = std::abs(a*pt.x + b*pt.y + c*pt.z + d) / norm;

        if (dist < 0.05f)   // ۵ سانتی‌متر تلرانس
            ground->points.push_back(pt);
        else
            obstacle->points.push_back(pt);
    }

    // ── ۵. Publish ─────────────────────────────────────────────
    sensor_msgs::msg::PointCloud2 ground_msg, obstacle_msg;
    pcl::toROSMsg(*ground, ground_msg);
    pcl::toROSMsg(*obstacle, obstacle_msg);

    ground_msg.header   = msg->header;
    obstacle_msg.header = msg->header;

    pub_ground_->publish(ground_msg);
    pub_obstacle_->publish(obstacle_msg);

    RCLCPP_INFO(this->get_logger(), "Ground: %zu | Obstacle: %zu",
                ground->size(), obstacle->size());
}

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GroundSegNode>());
    rclcpp::shutdown();
    return 0;
}
