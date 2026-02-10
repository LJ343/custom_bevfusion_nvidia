#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_WRITE_IMPLEMENTATION  // 预处理器宏定义

#include "bevfusion_node.hpp"

RosNode::RosNode(const std::string &model_name, const std::string &precision, const std::string &pkg_path) 
: Node("bevfusion_node"), pkg_path_(pkg_path), model_name_(model_name), precision_(precision)
{ 
  
  bevfusion_plugin_.reset(new BEVFusionNode(model_name_, precision_, pkg_path_));

  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("boundbox", 1);

  sub_img_f_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front/raw");
  sub_img_fl_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front_left/raw");
  sub_img_fr_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_front_right/raw");
  sub_img_b_  = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back/raw");
  sub_img_bl_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back_left/raw");
  sub_img_br_ = std::make_shared<message_filters::Subscriber<ImageMsg> >(this, "/cam_back_left/raw");
  sub_cloud_  = std::make_shared<message_filters::Subscriber<PCMsg> >(this, "/lidar_top"); 

  sync_ = std::make_shared<Sync>(MySyncPolicy(10), *sub_img_f_, *sub_img_fl_, *sub_img_fr_ ,*sub_img_b_, *sub_img_bl_, *sub_img_br_, *sub_cloud_);
  sync_->registerCallback(&RosNode::callback, this);
}

void RosNode::callback(
    const ImageMsg::SharedPtr msg_img_f,
    const ImageMsg::SharedPtr msg_img_fl,
    const ImageMsg::SharedPtr msg_img_fr,
    const ImageMsg::SharedPtr msg_img_b,
    const ImageMsg::SharedPtr msg_img_bl,
    const ImageMsg::SharedPtr msg_img_br,
    const PCMsg msg_cloud)
{
  // RCLCPP_INFO(this->get_logger(), "start");
  cv::Mat img_f, img_fl, img_fr, img_b, img_bl, img_br;
  pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>);

  img_f  = cv_bridge::toCvShare(msg_img_f,  "bgr8")->image;
  img_fl = cv_bridge::toCvShare(msg_img_fl, "bgr8")->image;
  img_fr = cv_bridge::toCvShare(msg_img_fr, "bgr8")->image;
  img_b  = cv_bridge::toCvShare(msg_img_b,  "bgr8")->image;
  img_bl = cv_bridge::toCvShare(msg_img_bl, "bgr8")->image;
  img_br = cv_bridge::toCvShare(msg_img_br, "bgr8")->image;


  pcl::fromROSMsg(msg_cloud, *cloud);
  // std::cout <<  img_br.size() << std::endl;
  // std::cout << cloud->points.size() << std::endl;

  // 这里可能是ros包中前向左右图搞反了, 所以交换fr_img, fl_img的位置
  std::vector<unsigned char *> images = load_images(img_f, img_fr, img_fl, img_b, img_bl, img_br);
  
  int lidar_num = cloud->points.size();
  float lidar_arr[lidar_num * 5];
  for(size_t i = 0; i < cloud->points.size(); ++i )
  {
    long index = i * 5;
    lidar_arr[index]     = cloud->points[i].x;
    lidar_arr[index + 1] = cloud->points[i].y;
    lidar_arr[index + 2] = cloud->points[i].z;
    lidar_arr[index + 3] = cloud->points[i].intensity;
    // lidar_arr[index + 4] = cloud->points[i].time;
    lidar_arr[index + 4] = 0;
  }
  std::vector<bevfusion::head::transbbox::BoundingBox> bboxes;
  bevfusion_plugin_->Inference(images, lidar_arr, cloud->points.size(),bboxes);
  std::cout << bboxes.size() <<" :bboxes"  << std::endl;
  pubilc_cube(bboxes);
}
void RosNode::pubilc_cube(std::vector<bevfusion::head::transbbox::BoundingBox> result) {
        visualization_msgs::msg::MarkerArray marker_array_msg;
        visualization_msgs::msg::Marker clear_marker;
        clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
        clear_marker.header.frame_id = "lidar_top";
        //clear_marker.header.stamp = "";
        clear_marker.ns = "";
        marker_array_msg.markers.push_back(clear_marker);
        for (size_t i = 0; i < result.size(); i++) {
            auto objResult = result[i];
            // Cube Marker
            visualization_msgs::msg::Marker cube_marker;
            cube_marker.header.frame_id = "lidar_top";
            //cube_marker.header.stamp = "";
            cube_marker.ns = "detection_cubes";
            cube_marker.id = i;
            cube_marker.type = visualization_msgs::msg::Marker::CUBE;
            cube_marker.action = visualization_msgs::msg::Marker::ADD;
            cube_marker.pose.position.x = objResult.position.x;
            cube_marker.pose.position.y = objResult.position.y;
            cube_marker.pose.position.z = objResult.size.h / 2;
            cube_marker.pose.orientation = getQuaternionFromHeading(objResult.z_rotation + M_PI / 2);
            cube_marker.scale.x = objResult.size.l;
            cube_marker.scale.y = objResult.size.w;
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
