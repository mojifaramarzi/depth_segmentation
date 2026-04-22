#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>        // ← جدید: حذف نقاط معلق لبه
#include <pcl/surface/mls.h>                           // ← جدید: صاف‌سازی سطح
#include <pcl/search/kdtree.h>                          // ← جدید: مورد نیاز MLS
#include <pcl/segmentation/sac_segmentation.h>
#include <CSF.h>
#include <vector>
#include <deque>                                        // ← جدید: temporal averaging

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
        // ── پارامترهای اصلی ───────────────────────────────────────────────────
        this->declare_parameter("input_topic",       "/camera/camera/depth/color/points");
        this->declare_parameter("cloth_resolution",  0.15);
        this->declare_parameter("rigidness",         2);
        this->declare_parameter("time_step",         0.65);
        this->declare_parameter("iterations",        500);
        this->declare_parameter("use_voxel_filter",  true);
        this->declare_parameter("voxel_size",        0.03);

        // ── پارامترهای SOR ────────────────────────────────────────────────────
        // هدف: حذف نقاط با توزیع آماری غیرعادی در کل ابر نقاط
        // mean_k: تعداد همسایه برای محاسبه میانگین فاصله (بیشتر = دقیق‌تر ولی کندتر)
        // std_thresh: آستانه انحراف معیار (کمتر = سخت‌گیرانه‌تر، پیشنهاد: 0.5–1.5)
        this->declare_parameter("sor_mean_k",        30);      // ← از 20 افزایش یافت
        this->declare_parameter("sor_std_thresh",    0.8);     // ← از 1.0 کاهش یافت (سخت‌گیرانه‌تر)

        // ── پارامترهای ROR (جدید) ─────────────────────────────────────────────
        // هدف: حذف flying pixels (نقاط معلق در لبه اجسام که depth camera تولید می‌کند)
        // radius: شعاع جستجو (متر) - باید متناسب با voxel_size باشد
        // min_neighbors: حداقل همسایه در radius برای نگه‌داشتن نقطه
        // نکته: اگر voxel_size=0.03 باشد، radius=0.08 تقریباً 2-3 voxel را پوشش می‌دهد
        this->declare_parameter("use_ror_filter",    true);
        this->declare_parameter("ror_radius",        0.08);    // متر
        this->declare_parameter("ror_min_neighbors", 5);       // حداقل همسایه

        // ── پارامترهای Temporal Averaging (جدید) ─────────────────────────────
        // هدف: کاهش نویز فریم‌به‌فریم با میانگین‌گیری از چند فریم اخیر
        // هشدار: این روش تأخیر اضافه می‌کند و برای محیط ثابت مناسب‌تر است
        // اگر ربات حرکت می‌کند، temporal_frames را به 1 تنظیم کنید
        this->declare_parameter("use_temporal_filter", false); // پیش‌فرض: خاموش
        this->declare_parameter("temporal_frames",     3);     // تعداد فریم برای میانگین

        // ── پارامترهای MLS (جدید) ─────────────────────────────────────────────
        // هدف: صاف‌سازی سطح و کاهش نویز محوری Z (خطای عمقی depth camera)
        // هشدار: MLS محاسبات سنگین دارد، فقط برای محیط‌های با نویز شدید فعال کنید
        // search_radius: شعاع جستجو برای فیت کردن سطح محلی (متر)
        this->declare_parameter("use_mls_filter",    false);   // پیش‌فرض: خاموش
        this->declare_parameter("mls_search_radius", 0.05);    // متر

        // ── پارامترهای RANSAC ────────────────────────────────────────────────
        this->declare_parameter("ransac_dist_thresh",   0.05);
        this->declare_parameter("ransac_eps_angle_deg", 25.0);
        this->declare_parameter("ground_plane_margin",  0.1);

        std::string input_topic = this->get_parameter("input_topic").as_string();

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            input_topic, 10,
            std::bind(&CSFGroundSegmentationNode::cloud_callback, this, std::placeholders::_1));

        // ── Publishers ────────────────────────────────────────────────────────
        pub_stage1_nan_removed_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage1_nan_removed",    10);
        pub_stage2_voxel_         = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2_voxel",          10);
        pub_stage2b_sor_          = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2b_sor",           10);
        pub_stage2c_ror_          = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2c_ror",           10); // ← جدید
        pub_stage2d_temporal_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2d_temporal",      10); // ← جدید
        pub_stage2e_mls_          = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage2e_mls",           10); // ← جدید
        pub_stage3_passthrough_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage3_passthrough",    10);
        pub_stage4_csf_ground_    = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_ground",     10);
        pub_stage4_csf_nonground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage4_csf_nonground",  10);
        pub_stage5_ransac_ground_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage5_ransac_ground",  10);
        pub_stage5_ransac_obst_   = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage5_ransac_obst",    10);
        pub_stage6_final_ground_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage6_final_ground",   10);
        pub_stage6_final_obst_    = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/stage6_final_obst",     10);

        RCLCPP_INFO(this->get_logger(), "CSF Ground Segmentation Node Started (Enhanced Noise Removal).");
        RCLCPP_INFO(this->get_logger(), "Pipeline: NaN → Voxel → SOR → ROR → Temporal → MLS → PassThrough → CSF → RANSAC×2");
    }

private:

    // ════════════════════════════════════════════════════════════════════════════
    // Temporal Averaging: میانگین‌گیری از چند فریم اخیر
    // روش: Voxel Grid روی فریم‌های ترکیب‌شده (نه میانگین مختصات خام)
    // ════════════════════════════════════════════════════════════════════════════
    pcl::PointCloud<pcl::PointXYZ>::Ptr apply_temporal_filter(
        const pcl::PointCloud<pcl::PointXYZ>::Ptr& current_frame)
    {
        int max_frames = this->get_parameter("temporal_frames").as_int();
        double vs = this->get_parameter("voxel_size").as_double();

        // اضافه کردن فریم جدید به تاریخچه
        frame_history_.push_back(current_frame);
        if ((int)frame_history_.size() > max_frames)
            frame_history_.pop_front();

        // ترکیب همه فریم‌ها
        pcl::PointCloud<pcl::PointXYZ>::Ptr merged(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto& frame : frame_history_)
            *merged += *frame;

        // Voxel Grid مجدد برای یکپارچه‌سازی (میانگین نقاط در هر voxel)
        pcl::PointCloud<pcl::PointXYZ>::Ptr averaged(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::VoxelGrid<pcl::PointXYZ> vg;
        vg.setInputCloud(merged);
        vg.setLeafSize(vs, vs, vs);
        vg.filter(*averaged);

        return averaged;
    }

    void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        const auto& hdr = msg->header;

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۱: تبدیل + حذف NaN
        // ════════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);

        std::vector<int> indices;
        pcl::removeNaNFromPointCloud(*cloud, *cloud, indices);

        if (cloud->empty()) {
            RCLCPP_WARN(this->get_logger(), "Stage1: empty cloud!");
            return;
        }

        publish_cloud(pub_stage1_nan_removed_, cloud, hdr);
        RCLCPP_INFO(this->get_logger(), "[S1] NaN removed: %zu pts", cloud->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۲: Voxel Grid
        // هدف: کاهش تراکم نقاط و یکسان‌سازی توزیع
        // ════════════════════════════════════════════════════════════════════════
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

        publish_cloud(pub_stage2_voxel_, cloud_filtered, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2] Voxel:  %zu pts", cloud_filtered->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۲b: Statistical Outlier Removal (SOR)
        // هدف: حذف نقاط با توزیع آماری غیرعادی در کل ابر نقاط
        // مناسب برای: نویز پراکنده در همه جهات
        // ════════════════════════════════════════════════════════════════════════
        {
            int    mean_k     = this->get_parameter("sor_mean_k").as_int();
            double std_thresh = this->get_parameter("sor_std_thresh").as_double();

            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_sor(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
            sor.setInputCloud(cloud_filtered);
            sor.setMeanK(mean_k);
            sor.setStddevMulThresh(std_thresh);
            sor.filter(*cloud_sor);
            cloud_filtered = cloud_sor;
        }

        if (cloud_filtered->empty()) {
            RCLCPP_WARN(this->get_logger(), "Stage2b: empty after SOR!");
            return;
        }

        publish_cloud(pub_stage2b_sor_, cloud_filtered, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2b] SOR:   %zu pts", cloud_filtered->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۲c: Radius Outlier Removal (ROR) ← جدید
        // هدف: حذف flying pixels (نقاط معلق در لبه اجسام)
        //
        // تفاوت با SOR:
        //   SOR: بر اساس میانگین فاصله آماری کل ابر نقاط کار می‌کند
        //   ROR: بر اساس تعداد همسایه در شعاع مشخص کار می‌کند
        //        → برای flying pixels که در لبه‌ها ایجاد می‌شوند مناسب‌تر است
        //
        // تنظیم:
        //   ror_radius کوچک‌تر + ror_min_neighbors بیشتر = سخت‌گیرانه‌تر
        //   ror_radius بزرگ‌تر + ror_min_neighbors کمتر = آسان‌گیرانه‌تر
        // ════════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_ror_filter").as_bool()) {
            double radius       = this->get_parameter("ror_radius").as_double();
            int    min_neighbors = this->get_parameter("ror_min_neighbors").as_int();

            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_ror(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
            ror.setInputCloud(cloud_filtered);
            ror.setRadiusSearch(radius);
            ror.setMinNeighborsInRadius(min_neighbors);
            ror.filter(*cloud_ror);
            cloud_filtered = cloud_ror;

            if (cloud_filtered->empty()) {
                RCLCPP_WARN(this->get_logger(), "Stage2c: empty after ROR! Adjust ror_radius or ror_min_neighbors.");
                return;
            }
        }

        publish_cloud(pub_stage2c_ror_, cloud_filtered, hdr);
        RCLCPP_INFO(this->get_logger(), "[S2c] ROR:   %zu pts", cloud_filtered->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۲d: Temporal Averaging ← جدید
        // هدف: کاهش نویز تصادفی فریم‌به‌فریم با میانگین‌گیری زمانی
        //
        // هشدار: این روش تأخیر اضافه می‌کند (temporal_frames × زمان فریم)
        // مناسب برای: محیط‌های نیمه‌ثابت (ربات کم‌سرعت یا ایستا)
        // نامناسب برای: ربات‌های پرسرعت یا محیط‌های پویا با موانع متحرک
        // ════════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_temporal_filter").as_bool()) {
            cloud_filtered = apply_temporal_filter(cloud_filtered);

            if (cloud_filtered->empty()) {
                RCLCPP_WARN(this->get_logger(), "Stage2d: empty after temporal filter!");
                return;
            }

            publish_cloud(pub_stage2d_temporal_, cloud_filtered, hdr);
            RCLCPP_INFO(this->get_logger(), "[S2d] Temporal(%ld frames): %zu pts",
                        this->get_parameter("temporal_frames").as_int(), cloud_filtered->size());
        }

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۲e: Moving Least Squares (MLS) ← جدید
        // هدف: صاف‌سازی سطح و کاهش نویز محوری Z (خطای عمقی depth camera)
        //
        // چگونه کار می‌کند:
        //   برای هر نقطه، یک چندجمله‌ای محلی به نقاط همسایه فیت می‌کند
        //   و مختصات نقطه را روی این سطح پروجکت می‌کند
        //
        // هشدار: MLS محاسبات سنگین دارد (O(n log n))
        //   برای ابر نقاط >50k pts ممکن است کُند باشد
        //   فقط اگر نویز محوری Z مشکل اصلی است فعال کنید
        // ════════════════════════════════════════════════════════════════════════
        if (this->get_parameter("use_mls_filter").as_bool()) {
            double search_radius = this->get_parameter("mls_search_radius").as_double();

            pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
            pcl::PointCloud<pcl::PointNormal> mls_points;  // MLS خروجی PointNormal دارد
            pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;

            mls.setComputeNormals(false);     // نرمال نیاز نداریم، فقط صاف‌سازی
            mls.setInputCloud(cloud_filtered);
            mls.setPolynomialOrder(2);        // درجه 2: تعادل بین دقت و سرعت
            mls.setSearchMethod(tree);
            mls.setSearchRadius(search_radius);
            mls.process(mls_points);

            // تبدیل PointNormal به PointXYZ
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_mls(new pcl::PointCloud<pcl::PointXYZ>);
            cloud_mls->reserve(mls_points.size());
            for (const auto& pt : mls_points.points) {
                if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z))
                    cloud_mls->push_back(pcl::PointXYZ(pt.x, pt.y, pt.z));
            }
            cloud_filtered = cloud_mls;

            if (cloud_filtered->empty()) {
                RCLCPP_WARN(this->get_logger(), "Stage2e: empty after MLS!");
                return;
            }

            publish_cloud(pub_stage2e_mls_, cloud_filtered, hdr);
            RCLCPP_INFO(this->get_logger(), "[S2e] MLS:   %zu pts", cloud_filtered->size());
        }

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۳: PassThrough
        //
        // سیستم مختصات depth camera:
        //   X → راست
        //   Y ↓ پایین  (Y مثبت = پایین‌تر از دوربین، Y منفی = بالاتر)
        //   Z → جلو (عمق)
        //
        // فیلتر Z: محدوده عمق (چقدر جلو)
        // فیلتر Y: محدوده ارتفاع ← جدید
        //   y_max باید متناسب با ارتفاع نصب دوربین باشد
        //   مثال: دوربین 1m بالای زمین → y_max = 1.2
        //   نقاطی که Y > y_max هستند زیر سطح زمین قرار دارند (نویز)
        // ════════════════════════════════════════════════════════════════════════
        {
            // فیلتر عمق (Z)
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_range(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PassThrough<pcl::PointXYZ> pass_z;
            pass_z.setInputCloud(cloud_filtered);
            pass_z.setFilterFieldName("z");
            pass_z.setFilterLimits(0.3, 6.0);
            pass_z.filter(*cloud_range);
            cloud_filtered = cloud_range;
        }
        {
            // فیلتر ارتفاع (Y) ← جدید
            // نقاط "زیر زمین" (Y خیلی بزرگ) و نقاط خیلی بالا را حذف می‌کند
            // ⚠️ y_max را متناسب با ارتفاع نصب دوربین تنظیم کنید
            pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_height(new pcl::PointCloud<pcl::PointXYZ>);
            pcl::PassThrough<pcl::PointXYZ> pass_y;
            pass_y.setInputCloud(cloud_filtered);
            pass_y.setFilterFieldName("y");
            // دوربین افقی با زاویه رو به پایین:
            //   نقاط زمین دور = Y بزرگ (چون دوربین افقی است و زمین پایین است)
            //   y_max باید به اندازه کافی بزرگ باشد تا زمین دور را شامل شود
            //   فرمول تقریبی: y_max ≈ camera_height + tan(tilt_angle) * max_range
            //   مثال: ارتفاع=0.8m، زاویه=15°، برد=6m → y_max ≈ 0.8 + 1.6 = 2.4m
            //   مقدار 3.0 مارجین کافی برای اکثر حالات دوربین افقی می‌دهد
            pass_y.setFilterLimits(-1.0, 3.0);
            pass_y.filter(*cloud_height);
            cloud_filtered = cloud_height;
        }

        if (cloud_filtered->empty()) {
            RCLCPP_WARN(this->get_logger(), "Stage3: empty after passthrough!");
            return;
        }

        publish_cloud(pub_stage3_passthrough_, cloud_filtered, hdr);
        RCLCPP_INFO(this->get_logger(), "[S3] PassThrough: %zu pts", cloud_filtered->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۴: CSF
        // نکته: تبدیل مختصات برای CSF:
        //   CSF_x = camera_x  (افقی)
        //   CSF_y = camera_z  (عمق)
        //   CSF_z = -camera_y (ارتفاع، معکوس چون Y دوربین رو به پایین است)
        // ════════════════════════════════════════════════════════════════════════
        std::vector<csf::Point> csf_points;
        csf_points.reserve(cloud_filtered->size());
        for (const auto& p : cloud_filtered->points)
            csf_points.push_back(csf::Point(p.x, p.z, -p.y));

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

        publish_cloud(pub_stage4_csf_ground_,    cloud_roi,     hdr);
        publish_cloud(pub_stage4_csf_nonground_, csf_nonground, hdr);
        RCLCPP_INFO(this->get_logger(), "[S4] CSF ground: %zu | non-ground: %zu",
                    cloud_roi->size(), csf_nonground->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۵: RANSAC روی cloud_roi (خروجی CSF ground)
        //
        // برای دوربین افقی با زاویه رو به پایین:
        //   SACMODEL_PERPENDICULAR_PLANE نرمال plane را با محور Y مقایسه می‌کند
        //   اگر زاویه دوربین زیاد باشد، plane زمین از eps_angle خارج می‌شود
        //   → از SACMODEL_PLANE استفاده می‌کنیم و شرط زاویه را خودمان بررسی می‌کنیم
        // ════════════════════════════════════════════════════════════════════════
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        pcl::PointIndices::Ptr      inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);

        double ransac_dist = this->get_parameter("ransac_dist_thresh").as_double();
        (void)this->get_parameter("ransac_eps_angle_deg"); // پارامتر نگه داشته می‌شود ولی در SACMODEL_PLANE استفاده نمی‌شود

        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);   // ← بدون قید زاویه، CSF قبلاً زمین را جدا کرده
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(ransac_dist);
        seg.setMaxIterations(1000);
        seg.setInputCloud(cloud_roi);
        seg.segment(*inliers, *coeffs);

        if (inliers->indices.empty() || coeffs->values.size() < 4) {
            RCLCPP_WARN(this->get_logger(), "[S5] RANSAC: plane not found!");
            return;
        }

        float a = coeffs->values[0], b = coeffs->values[1];
        float c = coeffs->values[2], d = coeffs->values[3];
        float norm_val = std::sqrt(a*a + b*b + c*c);

        float ground_margin = static_cast<float>(
            this->get_parameter("ground_plane_margin").as_double());

        pcl::PointCloud<pcl::PointXYZ>::Ptr ground(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_rejected(new pcl::PointCloud<pcl::PointXYZ>);

        // اعتبارسنجی: نرمال plane باید عمودی باشد (مؤلفه Y بزرگ)
        // برای زمین واقعی: |b/norm| باید بیشتر از cos(45°)=0.707 باشد
        // اگر plane عمودی بود (مثل دیوار) رد می‌کنیم
        float normal_y = std::abs(b / norm_val);
        if (normal_y < 0.5f) {
            RCLCPP_WARN(this->get_logger(),
                "[S5] RANSAC: plane found but not ground-like (normal_y=%.2f < 0.5, looks like a wall!)", normal_y);
            *ground += *cloud_roi;
        } else {
            for (const auto& pt : cloud_roi->points) {
                if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
                float dist = std::abs(a*pt.x + b*pt.y + c*pt.z + d) / norm_val;
                (dist < ground_margin ? ground : ground_rejected)->push_back(pt);
            }
            RCLCPP_INFO(this->get_logger(), "[S5] RANSAC plane normal_y=%.2f ✓", normal_y);
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle(new pcl::PointCloud<pcl::PointXYZ>);
        *obstacle  = *csf_nonground;
        *obstacle += *ground_rejected;

        publish_cloud(pub_stage5_ransac_ground_, ground,   hdr);
        publish_cloud(pub_stage5_ransac_obst_,   obstacle, hdr);
        RCLCPP_INFO(this->get_logger(),
                    "[S5] RANSAC1 ground: %zu | csf_nonground: %zu | ground_rejected: %zu → obstacle: %zu",
                    ground->size(), csf_nonground->size(), ground_rejected->size(), obstacle->size());

        // ════════════════════════════════════════════════════════════════════════
        // مرحله ۶: بازیابی زمین از دست رفته — بدون RANSAC دوم
        //
        // روش قبلی (RANSAC دوم روی obstacle) مشکل داشت:
        //   - RANSAC هر plane‌ای پیدا می‌کرد، حتی زیر زمین واقعی
        //   - باعث می‌شد نقاط obstacle اشتباهاً ground شوند
        //
        // روش جدید: از plane stage5 استفاده می‌کنیم
        //   هر نقطه obstacle که:
        //     ۱) فاصله‌اش از plane stage5 کمتر از ground_margin باشد
        //     ۲) نرمال Y آن مثبت باشد (بالای plane نه زیر آن)
        //   → به ground اضافه می‌شود
        // ════════════════════════════════════════════════════════════════════════
        pcl::PointCloud<pcl::PointXYZ>::Ptr ground_in_obstacle(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr true_obstacle(new pcl::PointCloud<pcl::PointXYZ>);

        // تعیین سمت دوربین نسبت به plane:
        //   origin دوربین = (0,0,0) در frame دوربین
        //   اگر plane equation برای origin مثبت بود → دوربین روی سمت مثبت است
        //   نقاط زمین باید همان سمت دوربین باشند (dist_signed همعلامت با origin)
        float origin_side = (d) / norm_val;  // a*0 + b*0 + c*0 + d = d
        // نقاطی روی سمت دوربین هستند که dist_signed همعلامت با origin_side باشد
        // یا به عبارت دیگر: origin_side * dist_signed > 0

        for (const auto& pt : obstacle->points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;

            float dist_signed = (a*pt.x + b*pt.y + c*pt.z + d) / norm_val;
            float dist_abs    = std::abs(dist_signed);

            // شرط ۱: نزدیک به plane زمین stage5 باشد
            // شرط ۲: روی سمت دوربین (بالای زمین) باشد، نه زیر زمین
            bool near_plane   = dist_abs < ground_margin * 1.5f;
            bool camera_side  = (origin_side * dist_signed) >= 0.0f;

            if (near_plane && camera_side) {
                ground_in_obstacle->push_back(pt);
            } else {
                true_obstacle->push_back(pt);
            }
        }

        RCLCPP_INFO(this->get_logger(), "[S6] plane-based recovered ground: %zu | kept as obstacle: %zu",
                    ground_in_obstacle->size(), true_obstacle->size());

        *ground += *ground_in_obstacle;

        publish_cloud(pub_stage6_final_ground_, ground,        hdr);
        publish_cloud(pub_stage6_final_obst_,   true_obstacle, hdr);
        RCLCPP_INFO(this->get_logger(), "[S6] Final ground: %zu | obstacles: %zu",
                    ground->size(), true_obstacle->size());
    }

    // ── Subscription ──────────────────────────────────────────────────────────
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;

    // ── Temporal filter state ─────────────────────────────────────────────────
    std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> frame_history_;

    // ── Debug publishers ──────────────────────────────────────────────────────
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage1_nan_removed_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2_voxel_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2b_sor_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2c_ror_;          // ← جدید
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2d_temporal_;     // ← جدید
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_stage2e_mls_;          // ← جدید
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