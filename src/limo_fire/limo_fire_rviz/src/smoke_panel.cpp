#include "limo_fire_rviz/smoke_panel.hpp"

#include <cmath>
#include <cstdio>

#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace limo_fire_rviz {

namespace {
// 노드 이름·인터페이스는 limo_fire_navigation smoke_mode 와 같게 (README "연기 모드")
const char* const kSet = "/smoke_mode/set";
const char* const kSave = "/smoke_mode/save_map";
const char* const kStatus = "/smoke_mode/status";
const char* const kPose = "/smoke_mode/pose";
}  // namespace

SmokePanel::SmokePanel(QWidget* parent) : rviz_common::Panel(parent) {
  button_ = new QPushButton;
  button_->setCheckable(true);
  button_->setMinimumHeight(36);
  state_label_ = new QLabel("상태: -");
  state_label_->setWordWrap(true);
  sensor_label_ = new QLabel;
  sensor_label_->setWordWrap(true);
  map_label_ = new QLabel;
  map_label_->setWordWrap(true);
  save_button_ = new QPushButton("갱신 지도 저장 (원본은 그대로)");
  detail_label_ = new QLabel;
  detail_label_->setWordWrap(true);
  detail_label_->setStyleSheet("color: gray;");
  auto* lay = new QVBoxLayout;
  lay->addWidget(button_);
  lay->addWidget(state_label_);
  lay->addWidget(sensor_label_);
  lay->addWidget(map_label_);
  lay->addWidget(save_button_);
  lay->addWidget(detail_label_);
  lay->addStretch(1);
  setLayout(lay);
  connect(button_, &QPushButton::clicked, this, &SmokePanel::onToggle);
  connect(save_button_, &QPushButton::clicked, this, &SmokePanel::onSave);
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &SmokePanel::refresh);
}

void SmokePanel::onInitialize() {
  node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
  client_ = node_->create_client<std_srvs::srv::SetBool>(kSet);
  save_client_ = node_->create_client<std_srvs::srv::Trigger>(kSave);
  sub_status_ = node_->create_subscription<limo_fire_msgs::msg::SmokeStatus>(
      kStatus, rclcpp::QoS(1).transient_local().reliable(), [this](limo_fire_msgs::msg::SmokeStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mu_);
        if (known_ && status_.active != m->active) sigma_xy_ = sigma_yaw_ = -1.0;
        known_ = true;
        status_ = *m;
      });
  sub_pose_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      kPose, 10, [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
        const auto& c = m->pose.covariance;   // 6×6 (x y z rx ry rz) 행 우선
        std::lock_guard<std::mutex> lk(mu_);
        sigma_xy_ = std::sqrt(std::max(0.0, std::max(c[0], c[7])));
        sigma_yaw_ = std::sqrt(std::max(0.0, c[35]));
      });
  timer_->start(500);
  refresh();
}

void SmokePanel::onToggle() {
  if (!client_ || !client_->service_is_ready()) {
    std::lock_guard<std::mutex> lk(mu_);
    error_ = std::string(kSet) + " 서비스 없음 — navigation.launch.xml(sim·real.launch.xml 의 Nav2)이 떠 있나? (저장 지도·지도 만들기 둘 다 됨)";
  } else {
    auto req = std::make_shared<std_srvs::srv::SetBool::Request>();
    std::lock_guard<std::mutex> lk(mu_);
    req->data = !status_.active;
    pending_ = true;
    error_.clear();
    client_->async_send_request(req, [this](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture f) {
      const auto r = f.get();
      std::lock_guard<std::mutex> lk(mu_);
      pending_ = false;
      // 상태는 /smoke_mode/status 가 바꾼다 — 여기서는 노드의 답만 보여 준다
      if (r->success) message_ = r->message;
      else error_ = "거절: " + r->message;
    });
  }
  refresh();
}

void SmokePanel::onSave() {
  if (save_client_ && save_client_->service_is_ready()) {
    std::lock_guard<std::mutex> lk(mu_);
    saving_ = true;
    error_.clear();
    save_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
                                     [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
                                       const auto r = f.get();
                                       std::lock_guard<std::mutex> lk(mu_);
                                       saving_ = false;
                                       if (r->success) saved_ = r->message;
                                       else error_ = "저장 못 함: " + r->message;
                                     });
  }
  refresh();
}

void SmokePanel::refresh() {
  const bool ready = client_ && client_->service_is_ready();
  const bool save_ready = save_client_ && save_client_->service_is_ready();
  std::lock_guard<std::mutex> lk(mu_);
  const bool on = known_ && status_.active;
  const bool wall = status_.localization == "wall";
  const bool rest = on && wall && status_.fallback;
  std::string state;
  if (!ready) state = "상태: 노드 없음 (/smoke_mode)";
  else if (!known_) state = "상태: 상태 토픽을 기다림";
  else if (!on) state = "상태: 평상시 — 라이다로 위치 추정(AMCL)";
  else if (rest) state = "상태: 연기 모드 — 바퀴 + IMU 만 (초음파 벽 맞추기 쉼: " + status_.reason + ")";
  else if (wall) state = "상태: 연기 모드 — 바퀴 + IMU + 초음파 벽 맞추기";
  else state = "상태: 연기 모드 — 바퀴 + IMU 만 (hold)";
  state_label_->setText(QString::fromStdString(state));
  state_label_->setStyleSheet(rest ? "color: #e67e00; font-weight: bold;" : "");

  sensor_label_->setText(on ? "라이다: 위치 추정에 안 씀 · 장애물 지도는 저장 지도 + 초음파로 찾은 장애물(가상 스캔)\n"
                              "카메라: 주행에 안 씀\n"
                              "속도 한도 걸림 · 나올 때 추정 자세를 AMCL 에 넘김"
                            : "");
  map_label_->setText(known_ ? QString("갱신 지도: 초음파로 더한 칸 %1 개 (화면 \"연기 갱신 지도\", 나와도 남음)")
                                   .arg(status_.added_cells)
                             : QString());

  button_->blockSignals(true);
  button_->setChecked(on);
  button_->blockSignals(false);
  button_->setText(on ? "연기 모드 ON  (누르면 평상시로)" : "연기 모드 OFF  (누르면 켬)");
  button_->setStyleSheet(on ? "background-color: #616161; color: white; font-weight: bold;" : "font-weight: bold;");
  button_->setEnabled(ready && known_ && !pending_);
  save_button_->setEnabled(save_ready && known_ && !saving_);
  save_button_->setText(saving_ ? "저장 중…" : "갱신 지도 저장 (원본은 그대로)");

  std::string d = error_;
  if (d.empty() && on && sigma_xy_ >= 0.0) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "추정 불확실성 1σ: 위치 %.2f m · 방향 %.1f°", sigma_xy_, sigma_yaw_ * 180.0 / M_PI);
    d = buf;
  }
  if (d.empty()) d = message_;
  if (!saved_.empty()) d += (d.empty() ? "" : "\n") + std::string("저장함: ") + saved_;
  detail_label_->setText(QString::fromStdString(d));
}

}  // namespace limo_fire_rviz

PLUGINLIB_EXPORT_CLASS(limo_fire_rviz::SmokePanel, rviz_common::Panel)
