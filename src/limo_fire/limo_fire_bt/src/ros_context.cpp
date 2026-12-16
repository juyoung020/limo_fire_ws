#include "limo_fire_bt/ros_context.hpp"

#include <algorithm>
#include <cmath>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace limo_fire_bt
{

namespace
{
// "a:=b" 목록 → 표
std::map<std::string, std::string> parse_pairs(const std::vector<std::string> & items, const rclcpp::Logger & log)
{
  std::map<std::string, std::string> out;
  for (const auto & s : items) {
    if (s.empty()) {continue;}   // 빈 목록 자리 ([""]: ROS 파라미터는 빈 배열 타입을 못 정함)
    const auto k = s.find(":=");
    if (k == std::string::npos) {
      RCLCPP_ERROR(log, "\"%s\": \"이름:=값\" 형식이 아님 — 무시", s.c_str());
      continue;
    }
    out[s.substr(0, k)] = s.substr(k + 2);
  }
  return out;
}
}  // namespace

RosContext::RosContext(rclcpp::Node::SharedPtr node)
: node_(std::move(node))
{
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);

  remap_ = parse_pairs(node_->declare_parameter<std::vector<std::string>>("topic_remap", {""}), logger());
  remap_.erase("");
  for (const auto & [k, v] : parse_pairs(
      node_->declare_parameter<std::vector<std::string>>("min_hz_override", {""}), logger()))
  {
    if (!k.empty()) {min_hz_[k] = std::stod(v);}
  }
  map_frame_ = node_->declare_parameter<std::string>("map_frame", "map");
  robot_frame_ = node_->declare_parameter<std::string>("robot_frame", "base_link");
  history_s_ = node_->declare_parameter<double>("detection_history_s", 15.0);
  // 탐지 좌표(컬러 영상) → 방향. 깊이를 못 믿을 때 대략 위치에 쓴다
  node_->declare_parameter<std::string>("camera_info_topic", "/camera/color/camera_info");
  // 탐지 상자 거리: 정렬된 깊이 영상에서 상자 가운데 box_shrink 부분의 하위 percentile 값 (object_map 과 같은 방식)
  node_->declare_parameter<std::string>("depth.topic", "/camera/depth/image_raw");
  node_->declare_parameter<double>("depth.box_shrink", 0.5);
  node_->declare_parameter<double>("depth.percentile", 0.3);
  node_->declare_parameter<double>("depth.min_m", 0.2);
  node_->declare_parameter<double>("depth.max_m", 5.0);

  event_pub_ = node_->create_publisher<std_msgs::msg::String>(
    node_->declare_parameter<std::string>("event_topic", "/mission/events"), rclcpp::QoS(50).reliable());

  // 요구조자 수색 요청: ros2 service call /mission/request_survivor_search std_srvs/srv/SetBool "{data: true}"
  survivor_srv_ = node_->create_service<std_srvs::srv::SetBool>("~/request_survivor_search",
      [this](std_srvs::srv::SetBool::Request::SharedPtr q, std_srvs::srv::SetBool::Response::SharedPtr r) {
        survivor_search_ = q->data;
        r->success = true;
        r->message = q->data ? "요구조자 수색 요청됨" : "요구조자 수색 요청 취소";
        RCLCPP_INFO(logger(), "%s", r->message.c_str());
      });

  // 순찰 켜기·끄기 (운용 화면 순찰 패널): ros2 service call /mission/set_patrol std_srvs/srv/SetBool "{data: true}"
  patrol_enabled_ = node_->declare_parameter<bool>("patrol.enabled_at_start", true);
  patrol_pub_ = node_->create_publisher<std_msgs::msg::Bool>("~/patrol_active", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Bool first;
  first.data = patrol_enabled_;
  patrol_pub_->publish(first);
  patrol_srv_ = node_->create_service<std_srvs::srv::SetBool>("~/set_patrol",
      [this](std_srvs::srv::SetBool::Request::SharedPtr q, std_srvs::srv::SetBool::Response::SharedPtr r) {
        set_patrol(q->data, "PANEL");
        r->success = true;
        r->message = q->data ? "순찰 켬" : "순찰 끔";
      });
  const std::string explorer = node_->has_parameter("explorer") ? node_->get_parameter("explorer").as_string() : "/explore";
  explore_enable_ = node_->create_client<std_srvs::srv::SetBool>(explorer + "/enable");
  explore_state_sub_ = node_->create_subscription<std_msgs::msg::String>(explorer + "/state",
      rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::String::ConstSharedPtr m) {
        explore_state_ = m->data;
        // 탐사 패널 버튼 등 BT 밖에서 탐사를 켜면 순찰을 끈다 (둘이 같이 목표를 내면 서로 끊는다)
        if (m->data == "running" && patrol_enabled_ && !bt_exploring_) {set_patrol(false, "EXPLORE_STARTED");}
      });

  // 발행자가 늦게 뜬 토픽도 첫 점검 전에 구독되게
  watch_timer_ = node_->create_wall_timer(std::chrono::seconds(1), [this]() {
      for (const auto & [name, mon] : rates_) {
        if (!mon.sub) {subscribe_rate(name);}
      }
    });
}

std::string RosContext::resolve(const std::string & name) const
{
  const auto it = remap_.find(name);
  return it == remap_.end() ? name : it->second;
}

double RosContext::min_hz(const std::string & name, double tree_value) const
{
  const auto it = min_hz_.find(name);
  return it == min_hz_.end() ? tree_value : it->second;
}

void RosContext::watch(const std::string & topic)
{
  const std::string name = resolve(topic);
  if (rates_.count(name)) {return;}
  rates_.emplace(name, RateMonitor{});
  subscribe_rate(name);
}

bool RosContext::subscribe_rate(const std::string & name)
{
  RateMonitor & mon = rates_.at(name);
  if (mon.sub) {return true;}
  // 타입은 그래프에서 찾는다. 아직 발행자가 없으면 watch_timer_ 가 다시 시도
  const auto all = node_->get_topic_names_and_types();
  const auto t = all.find(name);
  if (t == all.end() || t->second.empty()) {return false;}
  RateMonitor * m = &mon;
  rclcpp::Node * n = node_.get();
  // best effort 구독은 reliable·best effort 발행자 모두와 맞는다
  mon.sub = node_->create_generic_subscription(name, t->second.front(), rclcpp::SensorDataQoS(),
      [m, n](std::shared_ptr<const rclcpp::SerializedMessage>) {
        m->stamps.push_back(n->now());
        if (m->stamps.size() > 2000) {m->stamps.pop_front();}
      });
  return true;
}

std::optional<double> RosContext::rate(const std::string & topic, double window_s)
{
  watch(topic);
  const std::string name = resolve(topic);
  if (!subscribe_rate(name)) {return std::nullopt;}
  auto & st = rates_.at(name).stamps;
  const rclcpp::Time t_now = now();
  const rclcpp::Time from = t_now - rclcpp::Duration::from_seconds(window_s);
  while (!st.empty() && st.front() < t_now - rclcpp::Duration::from_seconds(std::max(window_s, 10.0))) {
    st.pop_front();
  }
  const auto n = std::count_if(st.begin(), st.end(), [&](const rclcpp::Time & s) {return s >= from;});
  return static_cast<double>(n) / window_s;
}

bool RosContext::is_hit(const vision_msgs::msg::Detection2DArray & msg, const std::string & cls, double min_score,
  double * u, double * w)
{
  double best = -1;
  for (const auto & d : msg.detections) {
    for (const auto & r : d.results) {
      if (r.hypothesis.class_id == cls && r.hypothesis.score >= min_score && r.hypothesis.score > best) {
        best = r.hypothesis.score;
        if (u) {*u = d.bbox.center.position.x;}
        if (w) {*w = d.bbox.size_x;}
      }
    }
  }
  return best >= 0;
}

int RosContext::detection_hits(const std::string & topic, const std::string & class_name, double min_score,
  double window_s, DetectionFrame * last)
{
  const std::string name = resolve(topic);
  auto it = detections_.find(name);
  if (it == detections_.end()) {
    it = detections_.emplace(name, DetectionHistory{}).first;
    DetectionHistory * h = &it->second;
    rclcpp::Node * n = node_.get();
    const double keep = history_s_;
    h->sub = node_->create_subscription<vision_msgs::msg::Detection2DArray>(name, rclcpp::SensorDataQoS(),
        [h, n, keep](vision_msgs::msg::Detection2DArray::ConstSharedPtr m) {
          const rclcpp::Time t = n->now();
          h->frames.push_back({t, m});
          while (!h->frames.empty() && (t - h->frames.front().stamp).seconds() > keep) {h->frames.pop_front();}
        });
  }
  const rclcpp::Time from = now() - rclcpp::Duration::from_seconds(window_s);
  int hits = 0;
  for (const auto & f : it->second.frames) {
    if (f.stamp >= from && is_hit(*f.msg, class_name, min_score)) {
      ++hits;
      if (last) {*last = f;}
    }
  }
  return hits;
}

std::optional<double> RosContext::since_last_detection(const std::string & topic, const std::string & class_name,
  double min_score)
{
  detection_hits(topic, class_name, min_score, 0.0);   // 구독 보장
  const auto & frames = detections_.at(resolve(topic)).frames;
  if (frames.empty()) {return std::nullopt;}
  // 탐지가 지금도 들어오는지: 마지막 장이 1 s 넘게 묵었으면 "안 보임" 을 믿을 수 없다
  if ((now() - frames.back().stamp).seconds() > 1.0) {return std::nullopt;}
  for (auto f = frames.rbegin(); f != frames.rend(); ++f) {
    if (is_hit(*f->msg, class_name, min_score)) {return (now() - f->stamp).seconds();}
  }
  return (now() - frames.front().stamp).seconds();   // 기록 안에서는 한 번도 안 보임
}

std::vector<MapObject> RosContext::objects(const std::string & topic, const std::string & class_name,
  double min_score)
{
  std::vector<MapObject> out;
  const auto msg = latest<vision_msgs::msg::Detection3DArray>(topic, rclcpp::QoS(1).reliable().transient_local());
  if (!msg) {return out;}
  for (const auto & d : msg->detections) {
    if (d.results.empty()) {continue;}
    const auto & h = d.results.front().hypothesis;
    if (h.class_id != class_name || h.score < min_score) {continue;}
    MapObject o;
    o.cls = h.class_id;
    o.id = d.id;
    o.score = h.score;
    o.p = {d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z};
    // 폭 (m): 물체 지도가 마스크로 잰 앞면 넓이의 √ (size.y), 마스크가 없던 물체는 상자 너비 (size.x). 둘 다 모르면 0
    o.size = d.bbox.size.y > 0 ? d.bbox.size.y : d.bbox.size.x;
    o.rough = d.results.front().pose.covariance[34] > 0.5;
    out.push_back(o);
  }
  return out;
}

std::optional<Pose2> RosContext::robot_pose()
{
  try {
    const auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    const auto & q = tf.transform.rotation;
    return Pose2{tf.transform.translation.x, tf.transform.translation.y,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(logger(), *node_->get_clock(), 5000, "로봇 위치 없음: %s", e.what());
    return std::nullopt;
  }
}

std::optional<double> RosContext::robot_pose_age()
{
  try {
    const auto tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    return (node_->now() - rclcpp::Time(tf.header.stamp, node_->get_clock()->get_clock_type())).seconds();
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

std::optional<double> RosContext::box_depth(const vision_msgs::msg::BoundingBox2D & box,
  const sensor_msgs::msg::CameraInfo & info)
{
  const auto img = latest<sensor_msgs::msg::Image>(param<std::string>("depth.topic"), rclcpp::SensorDataQoS());
  // 깊이가 컬러에 정렬돼 있어야(같은 frame, 같은 크기) 탐지 상자 좌표를 그대로 댈 수 있다
  if (!img || img->header.frame_id != info.header.frame_id || img->width != info.width ||
    img->height != info.height || (img->encoding != "16UC1" && img->encoding != "32FC1"))
  {
    return std::nullopt;
  }
  const double shrink = param<double>("depth.box_shrink");
  const double dmin = param<double>("depth.min_m"), dmax = param<double>("depth.max_m");
  const int x0 = std::max(0, static_cast<int>(box.center.position.x - box.size_x * shrink / 2));
  const int x1 = std::min(static_cast<int>(img->width) - 1, static_cast<int>(box.center.position.x + box.size_x * shrink / 2));
  const int y0 = std::max(0, static_cast<int>(box.center.position.y - box.size_y * shrink / 2));
  const int y1 = std::min(static_cast<int>(img->height) - 1, static_cast<int>(box.center.position.y + box.size_y * shrink / 2));
  std::vector<float> vals;
  for (int y = y0; y <= y1; ++y) {
    const uint8_t * row = img->data.data() + static_cast<size_t>(y) * img->step;
    for (int x = x0; x <= x1; ++x) {
      const float d = img->encoding == "16UC1" ?
        reinterpret_cast<const uint16_t *>(row)[x] * 0.001f : reinterpret_cast<const float *>(row)[x];
      if (std::isfinite(d) && d >= dmin && d <= dmax) {vals.push_back(d);}
    }
  }
  if (vals.size() < 5) {return std::nullopt;}
  // 하위 percentile: 불 뒤의 벽이 섞여도 앞쪽(불)을 고른다 (object_map 과 같은 방식)
  const auto k = static_cast<size_t>(param<double>("depth.percentile") * (vals.size() - 1));
  std::nth_element(vals.begin(), vals.begin() + k, vals.end());
  return vals[k];
}

std::optional<BoxFix> RosContext::locate_box(const vision_msgs::msg::BoundingBox2D & box)
{
  const auto info = latest<sensor_msgs::msg::CameraInfo>(
    param<std::string>("camera_info_topic"), rclcpp::SensorDataQoS());
  if (!info || info->k[0] <= 0 || info->k[4] <= 0) {return std::nullopt;}
  BoxFix fix;
  const auto measured = box_depth(box, *info);
  fix.measured = measured.has_value();
  const double z = measured.value_or(param<double>("approx_distance_m"));
  geometry_msgs::msg::PointStamped cam, map;
  cam.header.frame_id = info->header.frame_id;
  cam.point.x = (box.center.position.x - info->k[2]) * z / info->k[0];
  cam.point.y = (box.center.position.y - info->k[5]) * z / info->k[4];
  cam.point.z = z;
  try {
    map = tf_buffer_->transform(cam, map_frame_);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(logger(), *node_->get_clock(), 5000, "카메라 → 지도 TF 없음: %s", e.what());
    return std::nullopt;
  }
  fix.p = {map.point.x, map.point.y, map.point.z};
  fix.width_m = box.size_x * z / info->k[0];
  return fix;
}

int RosContext::create_incident(const MapPoint & where)
{
  const int id = next_incident_++;
  incidents_[id] = where;
  return id;
}

std::optional<int> RosContext::nearest_incident(const MapPoint & where, double radius_m) const
{
  std::optional<int> best;
  double best_d = radius_m;
  for (const auto & [id, p] : incidents_) {
    const double d = std::hypot(p.x - where.x, p.y - where.y);
    if (d <= best_d) {best_d = d; best = id;}
  }
  return best;
}

std::optional<MapPoint> RosContext::incident_location(int id) const
{
  const auto it = incidents_.find(id);
  if (it == incidents_.end()) {return std::nullopt;}
  return it->second;
}

void RosContext::mark_incident_handled(int id)
{
  incident_handled_[id] = now();
}

std::optional<double> RosContext::since_incident_handled(int id) const
{
  const auto it = incident_handled_.find(id);
  if (it == incident_handled_.end()) {return std::nullopt;}
  return (node_->now() - it->second).seconds();
}

void RosContext::set_patrol(bool on, const std::string & why)
{
  if (on == patrol_enabled_) {return;}
  patrol_enabled_ = on;
  std_msgs::msg::Bool m;
  m.data = on;
  patrol_pub_->publish(m);
  event(std::string("{\"event\":\"") + (on ? "PATROL_ON" : "PATROL_OFF") + "\",\"reason\":\"" + why + "\"}");
  if (on && explore_enable_->service_is_ready()) {
    auto q = std::make_shared<std_srvs::srv::SetBool::Request>();
    q->data = false;   // 순찰과 탐사가 같이 목표를 내지 않게 탐사를 끈다
    explore_enable_->async_send_request(q);
  }
}

bool RosContext::stop_outside_explore(const std::string & why)
{
  if (bt_exploring_ || (explore_state_ != "running" && explore_state_ != "navigating")) {return false;}
  if (!explore_enable_->service_is_ready()) {
    RCLCPP_WARN(logger(), "BT 밖에서 켠 탐사를 끄려 했으나 %s 서비스 없음", explore_enable_->get_service_name());
    return false;
  }
  auto q = std::make_shared<std_srvs::srv::SetBool::Request>();
  q->data = false;
  explore_enable_->async_send_request(q);
  event("{\"event\":\"EXPLORE_STOPPED\",\"reason\":\"" + why + "\"}");
  return true;
}

void RosContext::event(const std::string & json)
{
  std_msgs::msg::String m;
  m.data = json;
  event_pub_->publish(m);
  events_.emplace_back(now().seconds(), json);
  while (events_.size() > 10) {events_.pop_front();}
  RCLCPP_INFO(logger(), "[알림] %s", json.c_str());
}

}  // namespace limo_fire_bt
