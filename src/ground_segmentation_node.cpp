#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <vector>
#include <pcl/filters/passthrough.h>

// هدر کتابخانه CSF (باید در پوشه libs باشد)
#include <CSF.h>

class CSFGroundSegmentationNode : public rclcpp::Node
{
public:
    CSFGroundSegmentationNode() : Node("csf_ground_segmentation_node")
    {
        // پارامترهای CSF
        this->declare_parameter("input_topic", "/camera/camera/depth/color/points");
        this->declare_parameter("ground_topic", "/ground_points");
        this->declare_parameter("non_ground_topic", "/non_ground_points");
        
        // پارامترهای الگوریتم
        this->declare_parameter("cloth_resolution", 0.3);      // اندازه ذرات پارچه (بستگی به دانسیته ابر نقاط دارد)
        this->declare_parameter("rigidness", 3);               // سختی پارچه (1: سست، 3: سفت)
        this->declare_parameter("time_step", 0.65);            // گام زمانی شبیه‌سازی
        //this->declare_parameter("height_threshold", 0.3);      // آستانه ارتفاع برای تشخیص زمین
        this->declare_parameter("iterations", 500);            // تعداد تکرار شبیه‌سازی
        this->declare_parameter("use_voxel_filter", true);
        this->declare_parameter("voxel_size", 0.05);           // سایز ووکسل برای کاهش نقاط

        std::string input_topic = this->get_parameter("input_topic").as_string();
        
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(input_topic, 10, std::bind(&CSFGroundSegmentationNode::cloud_callback, this, std::placeholders::_1));
        ground_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("ground_points", 10);
        non_ground_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("non_ground_points", 10);

        RCLCPP_INFO(this->get_logger(), "CSF Ground Segmentation Node Started.");
    }

private:
    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        
        
        RCLCPP_INFO(this->get_logger(), "=== Callback called! Frame: %s, Points: %d x %d ===",
                msg->header.frame_id.c_str(), msg->width, msg->height);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        RCLCPP_INFO(this->get_logger(), "After fromROSMsg: %zu points", cloud->size());

        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

        RCLCPP_INFO(this->get_logger(), "After NaN removal: %zu points", cloud->size());
    

        if (cloud->empty()) return;

        // 2. کاهش تعداد نقاط (Voxel Grid) - برای دوربین‌های عمق‌سنج بسیار توصیه می‌شود
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>);
        if (this->get_parameter("use_voxel_filter").as_bool()) {
            pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
            voxel_filter.setInputCloud(cloud);
            voxel_filter.setLeafSize(
                this->get_parameter("voxel_size").as_double(),
                this->get_parameter("voxel_size").as_double(),
                this->get_parameter("voxel_size").as_double()
            );
            voxel_filter.filter(*cloud_filtered);
        } else {
            cloud_filtered = cloud;
        }

        // بعد از voxel filter اضافه کنید:
        // فیلتر نقاط خارج از محدوده depth
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_range(new pcl::PointCloud<pcl::PointXYZ>);    
        pcl::PassThrough<pcl::PointXYZ> pass;
        pass.setInputCloud(cloud_filtered);
        pass.setFilterFieldName("y");
        pass.setFilterLimits(-0.1, 6.0);  // فقط نقاط بین 10cm تا 6 متر
        pass.filter(*cloud_range);
        cloud_filtered = cloud_range;

        RCLCPP_INFO(this->get_logger(), "After range filter: %zu points", cloud_filtered->size());



        // 3. آماده‌سازی داده‌ها برای CSF
        // CSF انتظار دارد نقاط را به صورت لیست دریافت کند
        // نکته: اگر دوربین شما فریم Optical دارد (Z جلو، Y پایین، X راست)، 
        // باید نقاط را بچرخانید تا Z بالا باشد. در اینجا فرض می‌کنیم نقاط درست هستند.
        std::vector<csf::Point> csf_points;
        csf_points.reserve(cloud_filtered->size());
        
        for (const auto& p : cloud_filtered->points) {
            csf_points.push_back(csf::Point(p.x, -p.y, p.z));
        }

        // 4. اجرای CSF
        CSF csf;
        csf.setPointCloud(csf_points);
        
        // تنظیم پارامترها
        csf.params.bSloopSmooth = false; // معمولا برای دوربین‌های رباتیک false بهتر است
        csf.params.cloth_resolution = this->get_parameter("cloth_resolution").as_double();
        csf.params.rigidness = this->get_parameter("rigidness").as_int();
        csf.params.time_step = this->get_parameter("time_step").as_double();
        //csf.params.height_threshold = this->get_parameter("height_threshold").as_double();
        csf.params.interations = this->get_parameter("iterations").as_int(); // توجه: در سورس کد اصلی ممکن است iterations باشد

        std::vector<int> ground_indices, non_ground_indices;
        
        // اجرای فیلتر
        // این تابع اندیس نقاط زمین و غیر زمین را برمی‌گرداند
        csf.do_filtering(ground_indices, non_ground_indices, true);
        RCLCPP_INFO(this->get_logger(), 
            "Input: %zu | After CSF -> Ground: %zu | Non-ground: %zu",
            csf_points.size(), ground_indices.size(), non_ground_indices.size());
        
            // اگر ground_indices خالی بود، مشکل پارامترهاست
        if (ground_indices.empty()) {
            RCLCPP_WARN(this->get_logger(), "No ground points found! Check coordinate frame or parameters.");
        return;
        }
        // 5. ساخت ابر نقاط خروجی
        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr non_ground_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        // استخراج نقاط زمین
        ground_cloud->reserve(ground_indices.size());
        for (int idx : ground_indices) {
            ground_cloud->push_back(cloud_filtered->points[idx]);
        }

        // استخراج نقاط غیر زمین (موانع)
        non_ground_cloud->reserve(non_ground_indices.size());
        for (int idx : non_ground_indices) {
            non_ground_cloud->push_back(cloud_filtered->points[idx]);
        }

        // 6. انتشار پیام‌ها
        sensor_msgs::msg::PointCloud2 ground_msg, non_ground_msg;
        
        pcl::toROSMsg(*ground_cloud, ground_msg);
        ground_msg.header = msg->header;
        ground_pub_->publish(ground_msg);

        pcl::toROSMsg(*non_ground_cloud, non_ground_msg);
        non_ground_msg.header = msg->header;
        non_ground_pub_->publish(non_ground_msg);

        RCLCPP_INFO(this->get_logger(), "Points: %zu | Ground: %zu | Obstacles: %zu", 
                    cloud_filtered->size(), ground_indices.size(), non_ground_indices.size());
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr non_ground_pub_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CSFGroundSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}
