// controller_node.cpp
// [가제보 시뮬레이션용] 메인 코드 고급 기능(스무딩, 전후방 속도 패스, 정지 판정 최적화) 이식 버전

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class ControllerNode : public rclcpp::Node {
public:
    ControllerNode() : Node("controller_node") {
        // ── 파라미터 선언 ────────────────────────────────────────────────
        this->declare_parameter("stanley_k_base",         1.5);
        this->declare_parameter("stanley_k_speed_factor", 0.5);
        this->declare_parameter("stanley_k_cte",          1.0);
        this->declare_parameter("max_steer_angle_deg",    28.0);
        this->declare_parameter("stanley_v_min", 0.3);

        this->declare_parameter("v_max",       10.0 / 3.6);
        this->declare_parameter("v_min",        0.3);
        this->declare_parameter("ay_max",       2.5);
        this->declare_parameter("ax_max",       1.8);
        this->declare_parameter("ax_min",      -2.2);
        this->declare_parameter("wheelbase",    1.2);

        this->declare_parameter("preview_distance",  3.0);
        this->declare_parameter("speed_lpf_alpha",   0.35);

        this->declare_parameter("pid_kp",      1.1);
        this->declare_parameter("pid_ki",      0.05);
        this->declare_parameter("pid_kd",      0.02);
        this->declare_parameter("pid_i_limit", 3.0);
        this->declare_parameter("odom_timeout", 0.5);
        this->declare_parameter("a_max_up",   1.6);
        this->declare_parameter("a_max_down", 1.8);
        
        // [이식] 도착 판정 파라미터 추가
        this->declare_parameter("goal_tolerance", 0.5);

        load_parameters();

        // ── Pub / Sub ────────────────────────────────────────────────────
        path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
            "/global_path", 10,
            std::bind(&ControllerNode::path_callback, this, std::placeholders::_1));

        // [유지] 가제보용 /odom 토픽 사용
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&ControllerNode::odom_callback, this, std::placeholders::_1));

        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        timer_ = this->create_wall_timer(
            20ms, std::bind(&ControllerNode::on_timer, this));

        last_odom_time_ = this->now();
        last_ctrl_time_ = this->now();
        last_zero_log_  = this->now();

        RCLCPP_INFO(this->get_logger(), "Stanley Controller for Gazebo (Advanced) started.");
    }

private:
    struct Waypoint { double x, y, yaw, s, kappa, v_profile; };
    std::vector<Waypoint> path_data_;

    double curr_x_ = 0.0, curr_y_ = 0.0, curr_yaw_ = 0.0, curr_v_ = 0.0;
    double vel_i_ = 0.0, vel_prev_err_ = 0.0, v_target_lpf_ = 0.0, prev_v_cmd_ = 0.0;
    bool first_ctrl_ = true;

    rclcpp::Time last_odom_time_, last_ctrl_time_, last_zero_log_;
    std::string  path_frame_ = "unknown";

    double k_base_, k_speed_factor_, k_cte_, max_steer_rad_;
    double v_max_, v_min_, ay_max_, ax_max_, ax_min_, stanley_v_min_;
    double wheelbase_, preview_dist_, speed_alpha_;
    double v_kp_, v_ki_, v_kd_, v_ilim_, odom_timeout_, a_max_up_, a_max_down_;
    double goal_tolerance_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void load_parameters() {
        k_base_ = this->get_parameter("stanley_k_base").as_double();
        k_speed_factor_ = this->get_parameter("stanley_k_speed_factor").as_double();
        k_cte_ = this->get_parameter("stanley_k_cte").as_double();
        max_steer_rad_ = M_PI * this->get_parameter("max_steer_angle_deg").as_double() / 180.0;
        stanley_v_min_ = this->get_parameter("stanley_v_min").as_double();
        v_max_ = this->get_parameter("v_max").as_double();
        v_min_ = this->get_parameter("v_min").as_double();
        ay_max_ = this->get_parameter("ay_max").as_double();
        ax_max_ = this->get_parameter("ax_max").as_double();
        ax_min_ = this->get_parameter("ax_min").as_double();
        wheelbase_ = this->get_parameter("wheelbase").as_double();
        preview_dist_= this->get_parameter("preview_distance").as_double();
        speed_alpha_ = this->get_parameter("speed_lpf_alpha").as_double();
        v_kp_ = this->get_parameter("pid_kp").as_double();
        v_ki_ = this->get_parameter("pid_ki").as_double();
        v_kd_ = this->get_parameter("pid_kd").as_double();
        v_ilim_ = this->get_parameter("pid_i_limit").as_double();
        odom_timeout_ = this->get_parameter("odom_timeout").as_double();
        a_max_up_ = this->get_parameter("a_max_up").as_double();
        a_max_down_ = this->get_parameter("a_max_down").as_double();
        goal_tolerance_ = this->get_parameter("goal_tolerance").as_double();
    }

    // [이식] 메인 코드의 고급 곡률 스무딩 및 속도 프로파일(전후방 패스) 로직 이식
    void path_callback(const nav_msgs::msg::Path::SharedPtr msg) {
        if (msg->poses.empty()) return;
        path_frame_ = msg->header.frame_id;

        const size_t n = msg->poses.size();
        std::vector<Waypoint> new_path(n);
        double accum_s = 0.0;

        // ── 좌표 & 누적 거리 & yaw 계산 ──────────────────────────────────
        for (size_t i = 0; i < n; ++i) {
            new_path[i].x = msg->poses[i].pose.position.x;
            new_path[i].y = msg->poses[i].pose.position.y;

            if (i > 0) {
                double dx = new_path[i].x - new_path[i-1].x;
                double dy = new_path[i].y - new_path[i-1].y;
                accum_s += std::hypot(dx, dy);
                new_path[i-1].yaw = std::atan2(dy, dx);
            }
            new_path[i].s = accum_s;
        }
        new_path.back().yaw = (n > 1) ? new_path[n-2].yaw : 0.0;

        // ── 곡률 계산 (외접원 방법) ─────────────────────────────────────
        new_path[0].kappa = 0.0;
        new_path[n-1].kappa = 0.0;
        for (size_t i = 1; i + 1 < n; ++i) {
            auto& p1 = new_path[i-1];
            auto& p2 = new_path[i];
            auto& p3 = new_path[i+1];

            double signed_area = 0.5 * (p1.x*(p2.y-p3.y) + p2.x*(p3.y-p1.y) + p3.x*(p1.y-p2.y));
            double d12 = std::hypot(p1.x-p2.x, p1.y-p2.y);
            double d23 = std::hypot(p2.x-p3.x, p2.y-p3.y);
            double d31 = std::hypot(p3.x-p1.x, p3.y-p1.y);

            if (d12 * d23 * d31 > 1e-8)
                p2.kappa = (4.0 * std::abs(signed_area) / (d12 * d23 * d31))
                           * (signed_area >= 0.0 ? 1.0 : -1.0);
            else
                p2.kappa = 0.0;
        }
        if (n >= 2) {
            new_path[0].kappa   = new_path[1].kappa;
            new_path[n-1].kappa = new_path[n-2].kappa;
        }

        // ── 5-Point 곡률 스무딩 ──────────────────────────────────────────
        if (n >= 5) {
            std::vector<double> smoothed(n);
            for (size_t i = 0; i < n; ++i) {
                double sum = 0.0;
                int    cnt = 0;
                for (int k = -2; k <= 2; ++k) {
                    int j = static_cast<int>(i) + k;
                    if (j >= 0 && j < static_cast<int>(n)) {
                        sum += new_path[j].kappa;
                        ++cnt;
                    }
                }
                smoothed[i] = sum / cnt;
            }
            for (size_t i = 0; i < n; ++i)
                new_path[i].kappa = smoothed[i];
        }

        // ── 곡률 기반 속도 상한 설정 ─────────────────────────────────────
        for (auto& wp : new_path) {
            double kabs     = std::max(std::abs(wp.kappa), 1e-3);
            double v_curve  = std::sqrt(ay_max_ / kabs);
            wp.v_profile    = std::clamp(v_curve, v_min_, v_max_);
        }

        // ── 전방 패스 (가속 제한) ────────────────────────────────────────
        for (size_t i = 1; i < n; ++i) {
            double ds    = std::max(new_path[i].s - new_path[i-1].s, 1e-6);
            double v_lim = std::sqrt(std::max(
                new_path[i-1].v_profile * new_path[i-1].v_profile + 2.0 * ax_max_ * ds, 0.0));
            new_path[i].v_profile = std::min(new_path[i].v_profile, v_lim);
        }

        // ── 후방 패스 (감속 제한) ────────────────────────────────────────
        for (int i = static_cast<int>(n) - 2; i >= 0; --i) {
            double ds    = std::max(new_path[i+1].s - new_path[i].s, 1e-6);
            double v_lim = std::sqrt(std::max(
                new_path[i+1].v_profile * new_path[i+1].v_profile + 2.0 * std::abs(ax_min_) * ds, 0.0));
            new_path[i].v_profile = std::min(new_path[i].v_profile, v_lim);
        }

        path_data_ = std::move(new_path);
        if (!path_data_.empty()) v_target_lpf_ = path_data_[0].v_profile;

        // [이식] 버그 수정: 새 경로 갱신 시 제어 상태 초기화
        vel_i_ = 0.0;
        vel_prev_err_ = 0.0;
        first_ctrl_ = true;
        prev_v_cmd_ = curr_v_;
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        curr_x_ = msg->pose.pose.position.x;
        curr_y_ = msg->pose.pose.position.y;
        curr_v_ = msg->twist.twist.linear.x;
        const auto& q = msg->pose.pose.orientation;
        curr_yaw_ = std::atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z));
        last_odom_time_ = this->now();
    }

    void on_timer() {
        auto now = this->now();
        double dt = (now - last_ctrl_time_).seconds();
        if (dt <= 0.0) dt = 0.02;
        last_ctrl_time_ = now;

        if ((now - last_odom_time_).seconds() > odom_timeout_) {
            publish_zero("ODOM_TIMEOUT"); return;
        }
        if (path_data_.empty()) { publish_zero("NO_PATH"); return; }
        run_controller(dt);
    }

    void run_controller(double dt) {
        // 1. 전륜 위치 (Stanley)
        double fx = curr_x_ + wheelbase_ * std::cos(curr_yaw_);
        double fy = curr_y_ + wheelbase_ * std::sin(curr_yaw_);

        // 2. 도착점 확인 (최적화 반영: 전륜 기준 & 파라미터화 & 조기 종료)
        double dist_to_goal = std::hypot(path_data_.back().x - fx, path_data_.back().y - fy);
        if (dist_to_goal < goal_tolerance_) { 
            publish_zero("GOAL_REACHED");
            return;
        }

        // 3. 가장 가까운 경로점 탐색
        size_t idx = 0;
        double min_dist = std::numeric_limits<double>::max();
        for (size_t i = 0; i < path_data_.size(); ++i) {
            double d = std::hypot(path_data_[i].x - fx, path_data_[i].y - fy);
            if (d < min_dist) { min_dist = d; idx = i; }
        }

        if (idx >= path_data_.size() - 1) {
            idx = path_data_.size() - 1;
        }

        // 4. 속도 결정 (look-ahead)
        double target_s = path_data_[idx].s + preview_dist_;
        auto it = std::lower_bound(path_data_.begin(), path_data_.end(), target_s,
                    [](const Waypoint& wp, double s) { return wp.s < s; });

        double v_ref = (it == path_data_.end()) ? path_data_.back().v_profile : it->v_profile;
        v_target_lpf_ = (1.0 - speed_alpha_) * v_target_lpf_ + speed_alpha_ * v_ref;
        double v_target = std::clamp(v_target_lpf_, v_min_, v_max_);

        // 5. 조향 제어 (Stanley)
        double path_yaw    = path_data_[idx].yaw;
        double heading_err = wrap_angle(path_yaw - curr_yaw_);
        double dx = path_data_[idx].x - fx;
        double dy = path_data_[idx].y - fy;
        double cte = -std::sin(path_yaw) * dx + std::cos(path_yaw) * dy;

        double v_for_stanley = std::max(std::abs(curr_v_), stanley_v_min_); 
        double steer_feedback    = std::atan2(k_base_ * k_cte_ * cte, v_for_stanley + k_speed_factor_);
        
        // [이식] 메인 코드의 Feedforward(사전 조향) 항 추가
        double steer_feedforward = std::atan(wheelbase_ * path_data_[idx].kappa);
        double steer = std::clamp(heading_err + steer_feedback + steer_feedforward, 
                                  -max_steer_rad_, max_steer_rad_);

        // 6. 속도 PID
        double err = v_target - curr_v_;
        
        // [이식] 정차 시 적분 초기화 (Integral Windup 방지)
        if (v_target < 0.1) vel_i_ = 0.0;
        else vel_i_ = std::clamp(vel_i_ + err * dt, -v_ilim_, v_ilim_);

        double d_err = (dt > 0.0 && !first_ctrl_) ? (err - vel_prev_err_) / dt : 0.0;
        first_ctrl_   = false;
        vel_prev_err_ = err;

        double pid_out = v_kp_ * err + v_ki_ * vel_i_ + v_kd_ * d_err;
        double v_cmd_raw = std::clamp(v_target + pid_out, 0.0, v_max_);

        // 7. 실시간 가속도 제한
        double dv_up = a_max_up_   * dt;
        double dv_dn = a_max_down_ * dt;
        double v_cmd = std::clamp(v_cmd_raw, prev_v_cmd_ - dv_dn, prev_v_cmd_ + dv_up);
        prev_v_cmd_ = v_cmd;
        
        publish_control(v_cmd, steer);

        // [유지] 시뮬레이터 로깅
        RCLCPP_INFO(this->get_logger(), "Target Steer: %.2f deg, Curr Yaw: %.2f deg, CTE: %.2f", 
            steer * 180.0 / M_PI, curr_yaw_ * 180.0 / M_PI, cte);
    }

    static double wrap_angle(double a) {
        while (a >  M_PI) a -= 2.0 * M_PI;
        while (a < -M_PI) a += 2.0 * M_PI;
        return a;
    }

    // [유지] 가제보 시뮬레이션 환경에 필수적인 기구학(Yaw Rate) 변환 로직 보존!
    void publish_control(double v, double steer_angle) {
        geometry_msgs::msg::Twist msg;
        msg.linear.x = v;

        // stanley_v_min_ 을 분모 하한으로 사용해 0 나눗셈 방지
        double v_eff = std::max(std::abs(v), stanley_v_min_);
        
        // 가제보는 cmd_vel.angular.z를 차체의 각속도로 인식하므로, 아래 공식 필수 유지.
        msg.angular.z = (v_eff / wheelbase_) * std::tan(steer_angle);

        cmd_pub_->publish(msg);
    }

    void publish_zero(const std::string& reason) {
        geometry_msgs::msg::Twist msg;
        cmd_pub_->publish(msg);
        if ((this->now() - last_zero_log_).seconds() > 1.0) {
            RCLCPP_WARN(this->get_logger(), "Stop: %s", reason.c_str());
            last_zero_log_ = this->now();
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ControllerNode>());
    rclcpp::shutdown();
    return 0;
}