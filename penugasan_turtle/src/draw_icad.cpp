#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_srvs/srv/empty.hpp"
#include "turtlesim/srv/set_pen.hpp"
#include "turtlesim/srv/teleport_absolute.hpp"
#include "turtlesim/msg/pose.hpp"

using namespace std::chrono_literals;

struct Pose2D
{
    double x;
    double y;
    double theta; // radians
};

class DrawICAD : public rclcpp::Node
{
public:
    DrawICAD()
        : Node("draw_icad"), rate_hz_(120.0)
    {
        RCLCPP_INFO(this->get_logger(), "=== DrawICAD Constructor Started ===");

        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
        pen_cli_ = this->create_client<turtlesim::srv::SetPen>("/turtle1/set_pen");
        tele_cli_ = this->create_client<turtlesim::srv::TeleportAbsolute>("/turtle1/teleport_absolute");
        clear_cli_ = this->create_client<std_srvs::srv::Empty>("/clear");
        pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
            "/turtle1/pose", 10,
            [this](const turtlesim::msg::Pose &msg)
            {
                current_pose_.x = msg.x;
                current_pose_.y = msg.y;
                current_pose_.theta = msg.theta;
                has_pose_ = true;
                RCLCPP_DEBUG(this->get_logger(), "[POSE] x=%.3f y=%.3f th=%.3f", msg.x, msg.y, msg.theta);
            });

        RCLCPP_INFO(this->get_logger(), "Publisher, clients, and subscription created");

        // Give turtlesim time to come up when launched together
        timer_ = this->create_wall_timer(1s, std::bind(&DrawICAD::start, this));

        RCLCPP_INFO(this->get_logger(), "Timer created, will start drawing in 1 second...");
    }

private:
    void start()
    {
        timer_->cancel();
        RCLCPP_INFO(get_logger(), "Starting ICAD drawing sequence...");

        if (!wait_for_services())
        {
            RCLCPP_ERROR(get_logger(), "Required services unavailable. Exiting.");
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(get_logger(), "All services available!");
        clear();
        RCLCPP_INFO(get_logger(), "Canvas cleared");
        set_pen(true, 0, 0, 255, 3); // blue, width 3
        RCLCPP_INFO(get_logger(), "Pen set to blue");

        // Coordinate system: turtlesim is ~[0..11] in both axes.
        // We'll draw letters sized to fit nicely within the window.

        // Baseline parameters - optimized to stay within turtlesim canvas (0.5-10.5)
        const double start_x = 1.2;
        const double baseline_y = 3.0; // Starting Y position
        const double letter_w = 1.6;   // Letter width
        const double letter_h = 4.0;   // Letter height (baseline_y + letter_h = 7.0, safe within 11)
        const double spacing = 0.5;    // Spacing between letters

        Pose2D pose{start_x, baseline_y, 0.0};

        // Wait until we have initial pose
        RCLCPP_INFO(get_logger(), "Waiting for initial pose...");
        wait_for_pose();
        RCLCPP_INFO(get_logger(), "Pose received! Starting to draw...");

        // Draw I
        RCLCPP_INFO(get_logger(), "========================================");
        RCLCPP_INFO(get_logger(), "Drawing letter 'I' at position (%.2f, %.2f)...", pose.x, pose.y);
        draw_I(pose, letter_w, letter_h);
        RCLCPP_INFO(get_logger(), "✓ Letter 'I' complete!");
        pose.x += letter_w + spacing;

        // Draw C
        RCLCPP_INFO(get_logger(), "Drawing letter 'C' at position (%.2f, %.2f)...", pose.x, pose.y);
        draw_C(pose, letter_w, letter_h);
        RCLCPP_INFO(get_logger(), "✓ Letter 'C' complete!");
        pose.x += letter_w + spacing;

        // Draw A
        RCLCPP_INFO(get_logger(), "Drawing letter 'A' at position (%.2f, %.2f)...", pose.x, pose.y);
        draw_A(pose, letter_w, letter_h);
        RCLCPP_INFO(get_logger(), "✓ Letter 'A' complete!");
        pose.x += letter_w + spacing;

        // Draw D
        RCLCPP_INFO(get_logger(), "Drawing letter 'D' at position (%.2f, %.2f)...", pose.x, pose.y);
        draw_D(pose, letter_w, letter_h);
        RCLCPP_INFO(get_logger(), "✓ Letter 'D' complete!");

        RCLCPP_INFO(get_logger(), "========================================");
        RCLCPP_INFO(get_logger(), "✓ Finished drawing ICAD!");
        RCLCPP_INFO(get_logger(), "========================================");
        RCLCPP_INFO(get_logger(), "The turtle has completed drawing 'ICAD'.");
        RCLCPP_INFO(get_logger(), "Node will keep running. Press Ctrl+C to exit.");

        // Don't shutdown - keep node alive so drawing stays visible
        // User can manually stop with Ctrl+C
    }

    bool wait_for_services()
    {
        auto wait_one = [&](auto client, const char *name)
        {
            RCLCPP_INFO(get_logger(), "Waiting for service %s...", name);
            if (!client->wait_for_service(10s))
            {
                RCLCPP_WARN(get_logger(), "Service %s not available after 10 seconds", name);
                return false;
            }
            RCLCPP_INFO(get_logger(), "Service %s is ready!", name);
            return true;
        };
        return wait_one(pen_cli_, "/turtle1/set_pen") &&
               wait_one(tele_cli_, "/turtle1/teleport_absolute") &&
               wait_one(clear_cli_, "/clear");
    }

    void publish_stop()
    {
        geometry_msgs::msg::Twist tw;
        vel_pub_->publish(tw);
    }

    void sleep_ms(int ms) { rclcpp::sleep_for(std::chrono::milliseconds(ms)); }

    void clear()
    {
        auto req = std::make_shared<std_srvs::srv::Empty::Request>();
        auto fut = clear_cli_->async_send_request(req);

        // Simple blocking wait - executor will handle spinning
        auto status = fut.wait_for(2s);
        if (status == std::future_status::ready)
        {
            RCLCPP_INFO(get_logger(), "Clear service call successful");
        }
        else
        {
            RCLCPP_WARN(get_logger(), "Clear service call timed out");
        }
    }

    void set_pen(bool on, uint8_t r, uint8_t g, uint8_t b, uint8_t width)
    {
        auto req = std::make_shared<turtlesim::srv::SetPen::Request>();
        req->r = r;
        req->g = g;
        req->b = b;
        req->width = width;
        req->off = on ? 0 : 1;
        auto fut = pen_cli_->async_send_request(req);

        // Simple blocking wait - executor will handle spinning
        fut.wait_for(2s);
    }

    void teleport(double x, double y, double theta)
    {
        auto req = std::make_shared<turtlesim::srv::TeleportAbsolute::Request>();
        req->x = x;
        req->y = y;
        req->theta = theta;
        auto fut = tele_cli_->async_send_request(req);

        // Simple blocking wait - executor will handle spinning
        fut.wait_for(2s);

        publish_stop();
        sleep_ms(100); // Increased wait time for stability
    }
    void wait_for_pose()
    {
        rclcpp::Time t0 = now();
        rclcpp::Rate rate(20);
        while (rclcpp::ok() && !has_pose_)
        {
            rate.sleep(); // Sleep and let executor handle callbacks
            if ((now() - t0).seconds() > 2.0)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Waiting for /turtle1/pose...");
            }
            if ((now() - t0).seconds() > 5.0)
            {
                RCLCPP_ERROR(get_logger(), "Failed to receive pose after 5 seconds!");
                break;
            }
        }
    }

    static double normalize_angle(double a)
    {
        while (a > M_PI)
            a -= 2 * M_PI;
        while (a < -M_PI)
            a += 2 * M_PI;
        return a;
    }

    // Rotate in-place to face target point with tight tolerance
    void rotate_to_face(double tx, double ty, double ang_tol = 0.01)
    {
        const double max_ang = 4.0;
        const double k_ang = 8.0;
        rclcpp::Rate rate(rate_hz_);
        for (int i = 0; rclcpp::ok() && i < 2000; ++i)
        {
            double dx = tx - current_pose_.x;
            double dy = ty - current_pose_.y;
            double target_th = std::atan2(dy, dx);
            double e_th = normalize_angle(target_th - current_pose_.theta);
            if (std::abs(e_th) < ang_tol)
                break;
            geometry_msgs::msg::Twist tw;
            tw.angular.z = std::max(-max_ang, std::min(max_ang, k_ang * e_th));
            vel_pub_->publish(tw);
            rate.sleep();
        }
        publish_stop();
        sleep_ms(10);
    }

    // Move in a perfectly straight line towards (tx, ty).
    // Strategy: align heading tightly, move with zero angular velocity,
    // and if heading error grows beyond threshold, stop and re-align.
    void go_straight_to(double tx, double ty)
    {
        const double dist_tol = 0.03; // tighter for crisp corners
        const double ang_tol = 0.02;  // ~1.1 degrees
        const double max_lin = 2.0;
        const double k_lin = 3.0;

        rclcpp::Rate rate(rate_hz_);

        // Initial alignment
        rotate_to_face(tx, ty, ang_tol);

        for (int i = 0; rclcpp::ok() && i < 8000; ++i)
        {
            double dx = tx - current_pose_.x;
            double dy = ty - current_pose_.y;
            double dist = std::hypot(dx, dy);
            if (dist < dist_tol)
                break;

            // Check alignment; if off, re-align and continue
            double target_th = std::atan2(dy, dx);
            double e_th = normalize_angle(target_th - current_pose_.theta);
            if (std::abs(e_th) > ang_tol)
            {
                publish_stop();
                rotate_to_face(tx, ty, ang_tol);
                continue;
            }

            geometry_msgs::msg::Twist tw;
            tw.linear.x = std::max(0.0, std::min(max_lin, k_lin * dist));
            tw.angular.z = 0.0; // enforce straight line
            vel_pub_->publish(tw);
            rate.sleep();
        }
        publish_stop();
        sleep_ms(30);
    }

    // Draw polyline using teleport for movement (simple and reliable)
    void polyline(const std::vector<Pose2D> &pts, bool lift_between = false)
    {
        if (pts.empty())
            return;

        // Teleport to first point with pen up
        set_pen(false, 0, 0, 0, 1);
        sleep_ms(30);

        double theta = 0.0;
        if (pts.size() > 1)
        {
            double dx = pts[1].x - pts[0].x;
            double dy = pts[1].y - pts[0].y;
            theta = std::atan2(dy, dx);
        }

        teleport(pts[0].x, pts[0].y, theta);
        sleep_ms(50);

        // Pen down
        set_pen(true, 0, 0, 255, 3);
        sleep_ms(30);

        // Draw by teleporting to each point with small steps for smooth line
        for (size_t i = 1; i < pts.size(); ++i)
        {
            // Calculate how many interpolation steps based on distance
            double dx = pts[i].x - pts[i - 1].x;
            double dy = pts[i].y - pts[i - 1].y;
            double dist = std::hypot(dx, dy);
            int steps = std::max(1, static_cast<int>(dist / 0.1)); // 0.1 units per step (faster)

            // Interpolate from previous point to current point
            for (int s = 1; s <= steps; ++s)
            {
                double t = static_cast<double>(s) / static_cast<double>(steps);
                double x = pts[i - 1].x + t * dx;
                double y = pts[i - 1].y + t * dy;
                double th = std::atan2(dy, dx);

                teleport(x, y, th);
                sleep_ms(2); // Minimal delay for speed
            }

            if (lift_between && i + 1 < pts.size())
            {
                set_pen(false, 0, 0, 0, 1);
                sleep_ms(20);

                double next_theta = 0.0;
                if (i + 1 < pts.size())
                {
                    double dx2 = pts[i + 1].x - pts[i].x;
                    double dy2 = pts[i + 1].y - pts[i].y;
                    next_theta = std::atan2(dy2, dx2);
                }

                teleport(pts[i].x, pts[i].y, next_theta);
                sleep_ms(20);
                set_pen(true, 0, 0, 255, 3);
                sleep_ms(20);
            }
        }

        // Pen up at end
        set_pen(false, 0, 0, 0, 1);
        sleep_ms(30);
    }

    void draw_I(const Pose2D &origin, double w, double h)
    {
        double x = origin.x;
        double y = origin.y;
        // We'll draw as three separate strokes to avoid connecting segments.
        // Top bar
        polyline({{x, y + h, 0.0}, {x + w, y + h, 0.0}});
        // Stem
        polyline({{x + w / 2, y + h, 0.0}, {x + w / 2, y, 0.0}});
        // Bottom bar
        polyline({{x, y, 0.0}, {x + w, y, 0.0}});
    }

    void draw_C(const Pose2D &origin, double w, double h)
    {
        double x = origin.x;
        double y = origin.y;
        double r_x = w / 2.0;
        double r_y = h / 2.0;
        double cx = x + r_x;
        double cy = y + r_y;

        // Draw C: arc from top to bottom, opening on the right
        // Start from top (90°), go counter-clockwise to bottom (270°)
        // But leave a gap on the right side
        const int segments = 30;
        std::vector<Pose2D> pts;
        double start_ang = 60.0 * M_PI / 180.0; // Start near top-right
        double end_ang = 300.0 * M_PI / 180.0;  // End near bottom-right

        for (int i = 0; i <= segments; ++i)
        {
            // Go from start_ang to end_ang (decreasing angles, counter-clockwise)
            double a = start_ang + (end_ang - start_ang) * (double)i / (double)segments;
            double px = cx + r_x * std::cos(a);
            double py = cy + r_y * std::sin(a);
            pts.push_back({px, py, 0.0});
        }
        polyline(pts);
    }

    void draw_A(const Pose2D &origin, double w, double h)
    {
        double x = origin.x;
        double y = origin.y;
        double t = 0.0;
        double apex_x = x + w / 2.0;
        double apex_y = y + h;

        // Draw left leg: bottom-left to apex
        polyline({{x, y, t}, {apex_x, apex_y, t}});

        // Draw right leg: apex to bottom-right
        polyline({{apex_x, apex_y, t}, {x + w, y, t}});

        // Draw crossbar at 40% height
        double bar_y = y + 0.40 * h;
        double inset = 0.25 * w;
        polyline({{x + inset, bar_y, t}, {x + w - inset, bar_y, t}});
    }

    void draw_D(const Pose2D &origin, double w, double h)
    {
        double x = origin.x;
        double y = origin.y;
        double t = 0.0;

        // Draw vertical spine on the left
        polyline({{x, y, t}, {x, y + h, t}});

        // Draw curved right side - semi-ellipse from top to bottom
        double cx = x;       // Center x at the spine
        double rx = w * 0.9; // Radius for the curve (slightly less than full width)
        double ry = h / 2.0; // Vertical radius
        double cy = y + ry;  // Center y at middle height

        const int segments = 30;
        std::vector<Pose2D> pts;

        // Draw arc from top (90°) clockwise to bottom (270°) on the right side
        // Start at top of spine, curve to the right, end at bottom of spine
        for (int i = 0; i <= segments; ++i)
        {
            // Angle from 90° (top) to -90° (270°, bottom), going clockwise
            double a = M_PI / 2.0 - (M_PI * (double)i / (double)segments);
            double px = cx + rx * std::cos(a);
            double py = cy + ry * std::sin(a);
            pts.push_back({px, py, 0.0});
        }
        polyline(pts);
    }

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Client<turtlesim::srv::SetPen>::SharedPtr pen_cli_;
    rclcpp::Client<turtlesim::srv::TeleportAbsolute>::SharedPtr tele_cli_;
    rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_cli_;
    rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
    Pose2D current_pose_{};
    bool has_pose_{false};
    rclcpp::TimerBase::SharedPtr timer_;
    double rate_hz_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DrawICAD>();

    RCLCPP_INFO(node->get_logger(), "DrawICAD node created, spinning...");

    // Use MultiThreadedExecutor to allow nested spinning
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
