#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_WRITE_IMPLEMENTATION  // 预处理器宏定义

#include "bevfusion_node.hpp"

RosNode::RosNode(const std::string &model_name, const std::string &precision, const std::string &pkg_path) 
: Node("bevfusion_node"), pkg_path_(pkg_path), model_name_(model_name), precision_(precision)
{ 
  // ================= 强制修改开始 =================
  // 忽略传入的 precision 参数，强制设为 "fp16"
  // 这能避开 INT8 LSS 算子的崩溃 BUG
  std::string safe_precision = "int8"; 
  
  std::cout << "\033[1;33m[FORCE OVERRIDE] Forcing precision to: " << safe_precision << "\033[0m" << std::endl;

  // 使用 safe_precision 初始化插件
  bevfusion_plugin_.reset(new BEVFusionNode(model_name_, safe_precision, pkg_path_));
  // ================= 强制修改结束 =================
  
  // bevfusion_plugin_.reset(new BEVFusionNode(model_name_, precision_, pkg_path_));

  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("boundbox", 1);

  // sub_img_f_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front/raw");
  // sub_img_fl_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front_left/raw");
  // sub_img_fr_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front_right/raw");
  // sub_img_b_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back/raw");
  // sub_img_bl_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back_left/raw");
  // sub_img_br_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back_left/raw");
  // sub_cloud_  = std::make_shared<message_filters::Subscriber<PCMsg> >(this, "/lidar_top"); 

  // sub_img_f_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/miivii_gmsl/image0/resized");
  // sub_img_fd_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/miivii_gmsl/image4/resized");
  // sub_img_l_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/miivii_gmsl/image5/resized");
  // sub_img_b_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/miivii_gmsl/image6/resized");
  // sub_img_r_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/miivii_gmsl/image7/resized");
  // sub_cloud_  = std::make_shared<message_filters::Subscriber<PCMsg> >(this, "/merged/pointcloud"); 

  // 1. 先定义一个兼容性强的 QoS
  auto qos_sensor = rclcpp::SensorDataQoS(); 

  // 2. 修改订阅者初始化 (将默认的 this 换成 qos_sensor.get_rmw_qos_profile())
  sub_img_f_  = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "/miivii_gmsl/image0/resized", qos_sensor.get_rmw_qos_profile());
  sub_img_fd_ = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "/miivii_gmsl/image4", qos_sensor.get_rmw_qos_profile());
  sub_img_l_  = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "/miivii_gmsl/image5", qos_sensor.get_rmw_qos_profile());
  sub_img_b_  = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "/miivii_gmsl/image6", qos_sensor.get_rmw_qos_profile());
  sub_img_r_  = std::make_shared<message_filters::Subscriber<ImageMsg>>(this, "/miivii_gmsl/image7", qos_sensor.get_rmw_qos_profile());

  // 关键：给雷达也加上同样的 QoS
  sub_cloud_  = std::make_shared<message_filters::Subscriber<PCMsg>>(this, "/merged/pointcloud", qos_sensor.get_rmw_qos_profile());
  // sync_ = std::make_shared<Sync>(MySyncPolicy(10), *sub_img_f_, *sub_img_fl_, *sub_img_fr_ ,*sub_img_b_, *sub_img_bl_, *sub_img_br_, *sub_cloud_);
  // sync_ = std::make_shared<Sync>(MySyncPolicy(10), *sub_img_f_, *sub_img_fd_, *sub_img_l_ ,*sub_img_b_, *sub_img_r_,  *sub_cloud_);
  sync_ = std::make_shared<Sync>(MySyncPolicy(50), *sub_img_f_, *sub_img_fd_, *sub_img_l_ ,*sub_img_b_, *sub_img_r_,  *sub_cloud_);
  sync_->registerCallback(&RosNode::callback, this);
}

void RosNode::callback(
    // const ImageMsg::SharedPtr msg_img_f,
    // const ImageMsg::SharedPtr msg_img_fl,
    // const ImageMsg::SharedPtr msg_img_fr,
    // const ImageMsg::SharedPtr msg_img_b,
    // const ImageMsg::SharedPtr msg_img_bl,
    // const ImageMsg::SharedPtr msg_img_br,
    // const PCMsg msg_cloud)
    const ImageMsg::SharedPtr msg_img_f,
    const ImageMsg::SharedPtr msg_img_fd,
    const ImageMsg::SharedPtr msg_img_l,
    const ImageMsg::SharedPtr msg_img_b,
    const ImageMsg::SharedPtr msg_img_r,

    const PCMsg msg_cloud)
{
//     // 1. [新增] 打印图像尺寸日志 (为了防止刷屏，这里只在尺寸变化或第一次时打印，或者每次都打印)
//   // 这里的 %d 会显示实际收到的宽和高
//   RCLCPP_INFO_ONCE(this->get_logger(), 
//       "[DEBUG] Input Image Size Checked: %dx%d (Expected 1920x1536)", 
//       msg_img_f->width, msg_img_f->height);

// // 2. 严格检查所有 5 个相机
//   if (msg_img_f->width != 1920 || msg_img_f->height != 1536 ||
//       msg_img_fd->width != 1920 || msg_img_fd->height != 1536 ||
//       msg_img_l->width != 1920 || msg_img_l->height != 1536 ||
//       msg_img_b->width != 1920 || msg_img_b->height != 1536 ||
//       msg_img_r->width != 1920 || msg_img_r->height != 1536) 
//   {
//       // 如果尺寸不对，打印具体是哪个不对，并直接返回
//       RCLCPP_ERROR(this->get_logger(), 
//           "[FATAL] Size mismatch! F:%dx%d, FD:%dx%d, L:%dx%d, B:%dx%d, R:%dx%d",
//           msg_img_f->width, msg_img_f->height,
//           msg_img_fd->width, msg_img_fd->height,
//           msg_img_l->width, msg_img_l->height,
//           msg_img_b->width, msg_img_b->height,
//           msg_img_r->width, msg_img_r->height);
//       return; // 拒绝处理，防止崩溃
//   }

  // RCLCPP_INFO(this->get_logger(), "start");
  // cv::Mat img_f, img_fl, img_fr, img_b, img_bl, img_br;
  cv::Mat img_f, img_fd, img_l, img_b, img_r;
  pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);

  // img_f  = cv_bridge::toCvShare(msg_img_f,  "bgr8")->image;
  // img_fl = cv_bridge::toCvShare(msg_img_fl, "bgr8")->image;
  // img_fr = cv_bridge::toCvShare(msg_img_fr, "bgr8")->image;
  // img_b  = cv_bridge::toCvShare(msg_img_b,  "bgr8")->image;
  // img_bl = cv_bridge::toCvShare(msg_img_bl, "bgr8")->image;
  // img_br = cv_bridge::toCvShare(msg_img_br, "bgr8")->image;
  img_f  = cv_bridge::toCvShare(msg_img_f,  "bgr8")->image;
  img_fd = cv_bridge::toCvShare(msg_img_fd, "bgr8")->image;
  img_l = cv_bridge::toCvShare(msg_img_l, "bgr8")->image;
  img_b  = cv_bridge::toCvShare(msg_img_b,  "bgr8")->image;
  img_r = cv_bridge::toCvShare(msg_img_r, "bgr8")->image;
  

  pcl::fromROSMsg(msg_cloud, *cloud);
  // std::cout <<  img_br.size() << std::endl;
  // std::cout << cloud->points.size() << std::endl;

  // 这里可能是ros包中前向左右图搞反了, 所以交换fr_img, fl_img的位置
  // std::vector<unsigned char *> images = load_images(img_f, img_fr, img_fl, img_b, img_bl, img_br);
  std::vector<unsigned char *> images = load_images(img_f, img_fd, img_l, img_b, img_r);

  
  int lidar_num = cloud->points.size();
  // float lidar_arr[lidar_num * 5];
  float lidar_arr[lidar_num * 4];
  for(size_t i = 0; i < cloud->points.size(); ++i )
  {
    // long index = i * 5;
    long index = i * 4;
    lidar_arr[index]     = cloud->points[i].x;
    lidar_arr[index + 1] = cloud->points[i].y;
    lidar_arr[index + 2] = cloud->points[i].z;
    lidar_arr[index + 3] = cloud->points[i].intensity;
    // lidar_arr[index + 4] = cloud->points[i].time;
    // lidar_arr[index + 4] = 0;

  }
  std::vector<bevfusion::head::transbbox::BoundingBox> bboxes;
  bevfusion_plugin_->Inference(images, lidar_arr, cloud->points.size(),bboxes);
 
  std::cout << ">>> Detected " << bboxes.size() << " objects:" << std::endl;
  for (size_t i = 0; i < bboxes.size(); ++i) {
      // 打印每一个框的 ID 和 置信度(Score)
      // bboxes[i].id 就是模型输出的类别索引 (0, 1, 2...)
      std::cout << "   [Box " << i << "] ID: " << bboxes[i].id 
                << " | Score: " << bboxes[i].score << std::endl;
  }
  std::cout << "==================================" << std::endl;
  
  // std::cout << bboxes.size() <<" :bboxes"  << std::endl;
  pubilc_cube(bboxes);
}

// void RosNode::callback(
//     const ImageMsg::SharedPtr msg_img_f,
//     const ImageMsg::SharedPtr msg_img_fd,
//     const ImageMsg::SharedPtr msg_img_l,
//     const ImageMsg::SharedPtr msg_img_b,
//     const ImageMsg::SharedPtr msg_img_r,
//     const PCMsg msg_cloud)
// {
//   // 1. [新增] 打印图像尺寸日志 (为了防止刷屏，这里只在尺寸变化或第一次时打印，或者每次都打印)
//   // 这里的 %d 会显示实际收到的宽和高
//   RCLCPP_INFO_ONCE(this->get_logger(), 
//       "[DEBUG] Input Image Size Checked: %dx%d (Expected 1920x1536)", 
//       msg_img_f->width, msg_img_f->height);

//   // 2. 严格检查所有 5 个相机
//   if (msg_img_f->width != 1920 || msg_img_f->height != 1536 ||
//       msg_img_fd->width != 1920 || msg_img_fd->height != 1536 ||
//       msg_img_l->width != 1920 || msg_img_l->height != 1536 ||
//       msg_img_b->width != 1920 || msg_img_b->height != 1536 ||
//       msg_img_r->width != 1920 || msg_img_r->height != 1536) 
//   {
//       // 如果尺寸不对，打印具体是哪个不对，并直接返回
//       RCLCPP_ERROR(this->get_logger(), 
//           "[FATAL] Size mismatch! F:%dx%d, FD:%dx%d, L:%dx%d, B:%dx%d, R:%dx%d",
//           msg_img_f->width, msg_img_f->height,
//           msg_img_fd->width, msg_img_fd->height,
//           msg_img_l->width, msg_img_l->height,
//           msg_img_b->width, msg_img_b->height,
//           msg_img_r->width, msg_img_r->height);
//       return; // 拒绝处理，防止崩溃
//   }

//   cv::Mat img_f, img_fd, img_l, img_b, img_r;
//   pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);

//   // 转换图像 msg -> cv::Mat
//   img_f  = cv_bridge::toCvShare(msg_img_f,  "bgr8")->image;
//   img_fd = cv_bridge::toCvShare(msg_img_fd, "bgr8")->image;
//   img_l  = cv_bridge::toCvShare(msg_img_l,  "bgr8")->image;
//   img_b  = cv_bridge::toCvShare(msg_img_b,  "bgr8")->image;
//   img_r  = cv_bridge::toCvShare(msg_img_r,  "bgr8")->image;

//   // 转换点云 msg -> pcl
//   pcl::fromROSMsg(msg_cloud, *cloud);

//   // 加载图像数据到 GPU 友好的格式
//   std::vector<unsigned char *> images = load_images(img_f, img_fd, img_l, img_b, img_r);
//   std::vector<float> lidar_vec;
//   lidar_vec.reserve(cloud->points.size() * 4);
//   // int lidar_num = cloud->points.size();
//   // 依然分配最大可能的空间，防止栈溢出（如果点云极大建议用 std::vector）
//   // 注意：这里分配的是最大空间，但实际只填充 valid_points 个数据
//   // float lidar_arr[lidar_num * 4]; 
  
//   // 关键修改：点云过滤逻辑 
//   int valid_points = 0; // 有效点计数器
  
//   for(size_t i = 0; i < cloud->points.size(); ++i )
//   {
//     float x = cloud->points[i].x;
//     float y = cloud->points[i].y;
//     float z = cloud->points[i].z;
//     float intensity = cloud->points[i].intensity;

//     // [过滤] 剔除超出 BEV 检测范围的点
//     // 范围依据 config.yaml: x,y [-54, 54], z [-5, 3]
//     if (x < -54.0 || x > 54.0 || 
//         y < -54.0 || y > 54.0 || 
//         z < -5.0  || z > 5.0)  // Z轴稍微放宽一点点防止切掉车顶
//     {
//         continue; // 跳过这个无效点
//     }

//     // 2. NaN/Inf 检查：剔除无效数值
//     if (std::isnan(x) || std::isnan(y) || std::isnan(z)) {
//         continue;
//     }

//     // [填充] 这里的索引必须用 valid_points 计算，而不是 i
//     // 这样可以保证数组是紧凑的，没有空洞
//     // long index = valid_points * 4; 
//     // lidar_arr[index]     = x;
//     // lidar_arr[index + 1] = y;
//     // lidar_arr[index + 2] = z;
//     // lidar_arr[index + 3] = intensity;
//     lidar_vec.push_back(x);
//     lidar_vec.push_back(y);
//     lidar_vec.push_back(z);
//     lidar_vec.push_back(intensity);
    
//     valid_points++; // 计数有效点
//   }
//   // //

//   std::vector<bevfusion::head::transbbox::BoundingBox> bboxes;
  
//   // [关键] 传入 valid_points 而不是 cloud->points.size()
//   // 告诉推理引擎只处理这 valid_points 个点
//   // bevfusion_plugin_->Inference(images, lidar_arr, valid_points, bboxes);
//   bevfusion_plugin_->Inference(images, lidar_vec.data(), valid_points, bboxes);
  
//   std::cout << bboxes.size() <<" :bboxes detected"  << std::endl;
//   pubilc_cube(bboxes);
// }

void RosNode::pubilc_cube(std::vector<bevfusion::head::transbbox::BoundingBox> result) {
       visualization_msgs::msg::MarkerArray marker_array_msg;
        visualization_msgs::msg::Marker clear_marker;
        clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        clear_marker.header.frame_id = "base_link";
        //clear_marker.header.stamp = "";
        clear_marker.ns = "";
        marker_array_msg.markers.push_back(clear_marker);
        for (size_t i = 0; i < result.size(); i++) {
            auto objResult = result[i];
            // Cube Marker
            visualization_msgs::msg::Marker cube_marker;
            cube_marker.header.frame_id = "base_link";
            //cube_marker.header.stamp = "";
            cube_marker.ns = "detection_cubes";
            cube_marker.id = i;
            cube_marker.type = visualization_msgs::msg::Marker::CUBE;
            cube_marker.action = visualization_msgs::msg::Marker::ADD;
            cube_marker.pose.position.x = objResult.position.x;
            cube_marker.pose.position.y = objResult.position.y;
            cube_marker.pose.position.z = objResult.position.z;
            cube_marker.pose.orientation = getQuaternionFromHeading(-objResult.z_rotation );
            cube_marker.scale.x = objResult.size.w;
            cube_marker.scale.y = objResult.size.l;
            cube_marker.scale.z = objResult.size.h;           
            cube_marker.color.r = 255;
            cube_marker.color.g = 0;
            cube_marker.color.b = 255;
            cube_marker.color.a = 0.4;
            marker_array_msg.markers.push_back(cube_marker); 
        }
        marker_pub_->publish(marker_array_msg);
    }

geometry_msgs::msg::Quaternion RosNode::getQuaternionFromHeading(float heading) {
        geometry_msgs::msg::Quaternion q;
        q.w = std::cos(heading / 2);
        q.x = 0.0;
        q.y = 0.0;
        q.z = std::sin(heading / 2);
        return q;
}
