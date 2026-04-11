# Ground Segmentation ROS2 Node

ROS2 C++ node برای Ground Segmentation از خروجی Intel RealSense با استفاده از RANSAC.

## ساختار پکیج

```
ground_segmentation/
├── src/
│   └── ground_segmentation_node.cpp   ← کد اصلی
├── launch/
│   └── ground_seg.launch.py           ← فایل launch با bag file
├── CMakeLists.txt
├── package.xml
└── README.md
```

## پیش‌نیازها

```bash
# ROS2 Humble یا Iron
sudo apt install ros-$ROS_DISTRO-pcl-ros
sudo apt install ros-$ROS_DISTRO-pcl-conversions
sudo apt install libpcl-dev
```

## Build

```bash
# کپی پکیج در workspace
cp -r ground_segmentation ~/ros2_ws/src/

cd ~/ros2_ws
colcon build --packages-select ground_segmentation
source install/setup.bash
```

## اجرا با bag file

### روش ۱ - با Launch file
```bash
export BAG_PATH=/path/to/your/realsense.bag
ros2 launch ground_segmentation ground_seg.launch.py
```

### روش ۲ - اجرای جداگانه
```bash
# ترمینال ۱: پخش bag
ros2 bag play /path/to/your/realsense.bag --loop

# ترمینال ۲: نود segmentation
ros2 run ground_segmentation ground_segmentation_node \
  --ros-args \
  -p input_topic:=/camera/depth/color/points \
  -p distance_threshold:=0.03
```

## پیدا کردن نام تاپیک در bag file

```bash
# لیست تاپیک‌های موجود در bag
ros2 bag info /path/to/your/realsense.bag

# اگر تاپیک متفاوت بود، پارامتر input_topic را تغییر دهید
```

## مشاهده نتیجه در RViz2

```bash
rviz2
# اضافه کردن:
# - PointCloud2 از /ground_points   (رنگ سبز)
# - PointCloud2 از /obstacle_points (رنگ قرمز)
# - Fixed Frame را به frame_id موجود در bag تنظیم کنید
```

## تنظیم پارامترها

| پارامتر | پیش‌فرض | توضیح |
|---|---|---|
| `distance_threshold` | 0.03 | تلرانس RANSAC (متر) - کاهش = دقت بیشتر |
| `max_iterations` | 1000 | تعداد تکرار RANSAC |
| `voxel_size` | 0.02 | اندازه voxel برای downsample |
| `min_height` | -2.0 | حداقل ارتفاع (محور Y) |
| `max_height` | 2.0 | حداکثر ارتفاع (محور Y) |
| `enable_voxel_filter` | true | فعال/غیرفعال downsample |

## خروجی‌ها

- `/ground_points`   → نقاط تعلق به زمین
- `/obstacle_points` → نقاط تعلق به موانع
