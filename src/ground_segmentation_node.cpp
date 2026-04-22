#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/surface/mls.h>
#include <pcl/search/kdtree.h>
#include <CSF.h>
#include <vector>
#include <deque>
#include <numeric>

// ── helper ────────────────────────────────────────────────────────────────────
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
        // ── ورودی / فیلترهای اولیه ──────────────────────────────────────────
        this->declare_parameter("input_topic",       "/camera/camera/depth/color/points");
        this->declare_parameter("use_voxel_filter",  true);
        this->declare_parameter("voxel_size",        0.03);

        // SOR
        this->declare_parameter("sor_mean_k",        30);
        this->declare_parameter("sor_std_thresh",    0.8);

        // ROR
        this->declare_parameter("use_ror_filter",    true);
        this->declare_parameter("ror_radius",        0.08);
        this->declare_parameter("ror_min_neighbors", 5);

        // Temporal
        this->declare_parameter("use_temporal_filter", false);
        this->declare_parameter("temporal_frames",     3);

        // MLS
        this->declare_parameter("use_mls_filter",    false);
        this->declare_parameter("mls_search_radius", 0.05);

        // PassThrough
        this->declare_parameter("pass_z_min",  0.3);
        this->declare_parameter("pass_z_max",  6.0);
        this->declare_parameter("pass_y_min", -1.0);
        this->declare_parameter("pass_y_max",  3.0);

        // ── CSF ─────────────────────────────────────────────────────────────
        this->declare_parameter("cloth_resolution", 0.15);
        this->declare_parameter("rigidness",        2);
        this->declare_parameter("time_step",        0.65);
        this->declare_parameter("iterations",       500);

        // ── Height Threshold ─────────────────────────────────────────────────
        // بعد از CSF، میانگین Y نقاط ground = سطح زمین (y_mean)
        // نقاطی که Y > y_mean + height_threshold باشند زیر زمین‌اند → obstacle
        //
        // سیستم مختصات دوربین:  Y ↓ پایین
        //   y کوچک‌تر = بالاتر از زمین (موانع، هوا)
        //   y بزرگ‌تر = پایین‌تر از زمین (زیر زمین = نویز)
        //
        // راهنمای تنظیم:
        //   0.05m : فقط دقیقاً روی سطح زمین
        //   0.10m : مقدار پیش‌فرض، برای زمین تقریباً صاف
        //   0.20m : برای زمین ناهموار یا شیب‌دار
        this->declare_parameter("height_threshold", 0.10);

        std::string topic = this->get_parameter("input_topic").as_string();
        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            topic, 10,
            std::bind(&CSFGroundSegmentationNode::cloud_callback, this, std::placeholders::_1));

        // ── publishers ───────────────────────────────────────────────────────
        pub_s1_nan_       = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage1_nan_removed",   10);
        pub_s2_voxel_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2_voxel",         10);
        pub_s2b_sor_      = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2b_sor",          10);
        pub_s2c_ror_      = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2c_ror",          10);
        pub_s2d_temporal_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2d_temporal",     10);
        pub_s2e_mls_      = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2e_mls",          10);
        pub_s3_pass_      = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage3_passthrough",   10);
        pub_s4_ground_    = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_ground",    10);
        pub_s4_nonground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_nonground", 10);
        pub_ground_       = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ground",                     10);
        pub_obstacle_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/obstacle",                   10);

        RCLCPP_INFO(this->get_logger(), "Node started.");
        RCLCPP_INFO(this->get_logger(), "Pipeline: NaN→Voxel→SOR→ROR→Temporal→MLS→PassThrough→CSF→HeightThreshold");
    }

private:

    pcl::PointCloud<pcl::PointXYZ>::Ptr apply_temporal_filter(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& cur)
    {
        int    n  = this->get_parameter("temporal_frames").as_int();
        double vs = this->get_parameter("voxel_size").as_double();

        frame_history_.push_back(cur);
        if ((int)frame_history_.size() > n) frame_history_.pop_front();

        pcl::PointCloud<pcl::PointXYZ>::Ptr merged(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto& f : frame_history_) *merged += *f;

        pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> vg;
        vg.setInputCloud(merged);
        vg.setLeafSize((float)vs, (float)vs, (float)vs);
        vg.filter(*out);
        return out;
    }

    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        const auto& hdr = msg->header;

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۱: NaN removal
        // ════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr cf(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cf);
        std::vector<int> dummy;
        pcl::removeNaNFromPointCloud(*cf, *cf, dummy);
        if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S1] empty!"); return; }
        publish_cloud(pub_s1_nan_, cf, hdr);
        RCLCPP_INFO(this->get_logger(), "[S1] %zu pts", cf->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۲: Voxel Grid
        // ════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_voxel_filter").as_bool()) {
            float vs = (float)this->get_parameter("voxel_size").as_double();
            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::VoxelGrid<pcl::PointXYZ> vg;
            vg.setInputCloud(cf); vg.setLeafSize(vs, vs, vs); vg.filter(*tmp);
            cf = tmp;
        }
        publish_cloud(pub_s2_voxel_, cf, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2] Voxel: %zu pts", cf->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۲b: SOR
        // ════════════════════════════════════════════════════════════════════
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
            sor.setInputCloud(cf);
            sor.setMeanK(this->get_parameter("sor_mean_k").as_int());
            sor.setStddevMulThresh(this->get_parameter("sor_std_thresh").as_double());
            sor.filter(*tmp);
            cf = tmp;
        }
        if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S2b] empty after SOR!"); return; }
        publish_cloud(pub_s2b_sor_, cf, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2b] SOR: %zu pts", cf->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۲c: ROR (flying pixels)
        // ════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_ror_filter").as_bool()) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
            ror.setInputCloud(cf);
            ror.setRadiusSearch(this->get_parameter("ror_radius").as_double());
            ror.setMinNeighborsInRadius(this->get_parameter("ror_min_neighbors").as_int());
            ror.filter(*tmp);
            cf = tmp;
            if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S2c] empty after ROR!"); return; }
        }
        publish_cloud(pub_s2c_ror_, cf, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2c] ROR: %zu pts", cf->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۲d: Temporal
        // ════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_temporal_filter").as_bool()) {
            cf = apply_temporal_filter(cf);
            if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S2d] empty!"); return; }
            publish_cloud(pub_s2d_temporal_, cf, hdr);
            RCLCPP_INFO(this->get_logger(), "[S2d] Temporal: %zu pts", cf->size());
        }

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۲e: MLS
        // ════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_mls_filter").as_bool()) {
            pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
            pcl::PointCloud<pcl::PointNormal> mls_out;
            pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
            mls.setComputeNormals(false);
            mls.setInputCloud(cf);
            mls.setPolynomialOrder(2);
            mls.setSearchMethod(tree);
            mls.setSearchRadius(this->get_parameter("mls_search_radius").as_double());
            mls.process(mls_out);

            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            tmp->reserve(mls_out.size());
            for (const auto& p : mls_out.points)
                if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z))
                    tmp->push_back({p.x, p.y, p.z});
            cf = tmp;
            if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S2e] empty after MLS!"); return; }
            publish_cloud(pub_s2e_mls_, cf, hdr);
            RCLCPP_INFO(this->get_logger(), "[S2e] MLS: %zu pts", cf->size());
        }

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۳: PassThrough  (Z = عمق،  Y = ارتفاع)
        // ════════════════════════════════════════════════════════════════════
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PassThrough<pcl::PointXYZ> pz;
            pz.setInputCloud(cf); pz.setFilterFieldName("z");
            pz.setFilterLimits(
                (float)this->get_parameter("pass_z_min").as_double(),
                (float)this->get_parameter("pass_z_max").as_double());
            pz.filter(*tmp); cf = tmp;
        }
        {
            pcl::PointCloud<pcl::PointXYZ>::Ptr tmp(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PassThrough<pcl::PointXYZ> py;
            py.setInputCloud(cf); py.setFilterFieldName("y");
            py.setFilterLimits(
                (float)this->get_parameter("pass_y_min").as_double(),
                (float)this->get_parameter("pass_y_max").as_double());
            py.filter(*tmp); cf = tmp;
        }
        if (cf->empty()) { RCLCPP_WARN(this->get_logger(), "[S3] empty after passthrough!"); return; }
        publish_cloud(pub_s3_pass_, cf, hdr);
        RCLCPP_INFO(this->get_logger(), "[S3] PassThrough: %zu pts", cf->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۴: CSF
        //
        // تبدیل مختصات:  CSF_x=cam_x,  CSF_y=cam_z,  CSF_z=-cam_y
        // (Y دوربین رو به پایین است، CSF انتظار Z رو به بالا دارد)
        // ════════════════════════════════════════════════════════════════════
        std::vector<csf::Point> csf_pts;
        csf_pts.reserve(cf->size());
        for (const auto& p : cf->points)
            csf_pts.push_back(csf::Point(p.x, p.z, -p.y));

        CSF csf;
        csf.setPointCloud(csf_pts);
        csf.params.bSloopSmooth     = false;
        csf.params.cloth_resolution = this->get_parameter("cloth_resolution").as_double();
        csf.params.rigidness        = this->get_parameter("rigidness").as_int();
        csf.params.time_step        = this->get_parameter("time_step").as_double();
        csf.params.interations      = this->get_parameter("iterations").as_int();

        std::vector<int> gi, ngi;
        csf.do_filtering(gi, ngi, true);
        if (gi.empty()) { RCLCPP_WARN(this->get_logger(), "[S4] CSF: no ground!"); return; }

        pcl::PointCloud<pcl::PointXYZ>::Ptr csf_ground(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr csf_nonground(new pcl::PointCloud<pcl::PointXYZ>);
        csf_ground->reserve(gi.size());
        for (int i : gi)  csf_ground->push_back(cf->points[i]);
        csf_nonground->reserve(ngi.size());
        for (int i : ngi) csf_nonground->push_back(cf->points[i]);

        publish_cloud(pub_s4_ground_,    csf_ground,    hdr);
        publish_cloud(pub_s4_nonground_, csf_nonground, hdr);
        RCLCPP_INFO(this->get_logger(), "[S4] CSF ground: %zu | non-ground: %zu",
                    csf_ground->size(), csf_nonground->size());

        // ════════════════════════════════════════════════════════════════════
        // مرحله ۵: Height Threshold
        //
        // چرا لازم است:
        //   CSF گاهی نقاطی را که کمی زیر سطح زمین هستند (نویز depth camera)
        //   به اشتباه ground تشخیص می‌دهد.
        //
        // روش:
        //   ۱) میانگین Y نقاط ground = y_mean  (سطح زمین تخمینی)
        //   ۲) y_max_ground = y_mean + height_threshold
        //   ۳) نقاطی که Y > y_max_ground هستند → زیر زمین → obstacle
        //
        // یادآوری: Y دوربین رو به پایین است
        //   Y بزرگ‌تر = پایین‌تر در فضا
        //   پس  Y > y_max_ground  یعنی نقطه زیر سطح زمین است
        // ════════════════════════════════════════════════════════════════════
        double sum_y = 0.0;
        for (const auto& p : csf_ground->points) sum_y += p.y;
        float y_mean        = (float)(sum_y / (double)csf_ground->size());
        float thr           = (float)this->get_parameter("height_threshold").as_double();
        float y_max_ground  = y_mean + thr;

        pcl::PointCloud<pcl::PointXYZ>::Ptr final_ground(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr final_obstacle(new pcl::PointCloud<pcl::PointXYZ>);
        final_ground->reserve(csf_ground->size());
        final_obstacle->reserve(csf_ground->size() + csf_nonground->size());

        int rejected = 0;
        for (const auto& p : csf_ground->points) {
            if (p.y <= y_max_ground)
                final_ground->push_back(p);
            else {
                final_obstacle->push_back(p);
                ++rejected;
            }
        }
        *final_obstacle += *csf_nonground;

        RCLCPP_INFO(this->get_logger(),
            "[S5] y_mean=%.3f  threshold=%.3f  y_max=%.3f  rejected_below=%d",
            y_mean, thr, y_max_ground, rejected);
        RCLCPP_INFO(this->get_logger(), "[S5] Final → ground: %zu | obstacle: %zu",
                    final_ground->size(), final_obstacle->size());

        publish_cloud(pub_ground_,   final_ground,   hdr);
        publish_cloud(pub_obstacle_, final_obstacle, hdr);
    }

    // ── members ───────────────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> frame_history_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s1_nan_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s2_voxel_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s2b_sor_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s2c_ror_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s2d_temporal_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s2e_mls_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s3_pass_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s4_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_s4_nonground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_ground_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_obstacle_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CSFGroundSegmentationNode>());
    rclcpp::shutdown();
    return 0;
}