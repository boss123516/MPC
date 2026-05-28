/**
 * F1Tenth MPPI Controller — Curvature-Adaptive Stable Racing Edition (Enhanced Visuals)
 *
 * 설계 고도화 포인트:
 * 1. [시각성 개선] pub_waypoints() 내 스케일을 0.05 -> 0.18로 상향하여 RViz에서 웨이포인트가 굵고 선명하게 보임
 * 2. get_ref() 내 vp 연산을 wps_ 속도 프로파일과 연동하여 코너 진입 시 예측 창(Window) 동적 압축 성공
 * 3. Q_CTE(2.5), Q_YAW(6.0) 가이드 레일을 복원하여 복잡한 코너 구조물 시각성 확보
 * 4. LAMBDA = 12.0 상향으로 엘리트 경로 간의 부드러운 합의(Blending) 유도 -> 조향 털기 제어
 * 5. Q_LOOP_KILL 안티 루핑 및 OpenMP 멀티스레딩 최적화 유지
 * 6. HeadingStabilizer 추가: FTG식 final heading 안정화 로직을 MPPI yaw target에 주입
 */

#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <algorithm>
#include <numeric>
#include <random>
#include <omp.h>

#include <Eigen/Dense>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "mpc/heading_stabilizer.hpp"

using namespace std::chrono_literals;
constexpr int X=0, Y=1, V=2, YAW=3;

inline double wrap_pi(double a){
    double r=std::fmod(a+M_PI,2*M_PI);
    return (r<0)?r+2*M_PI-M_PI:r-M_PI;
}

struct Config {
    int    K = 60, TK = 10;
    double DT = 0.04, WB = 0.33;

    double LAMBDA      = 12.0; 
    double NOISE_STEER = 0.30; 
    double NOISE_A     = 1.5;

    double MAX_V=15.0, MIN_V=2.0, MAX_A=20.0, MAX_STEER=0.4189;

    // 비용 가중치 최적 밸런싱
    double Q_CTE=1000.0;    
    double Q_LAG=0.0;    
    double Q_V=28.0;     
    double Q_YAW=6.0;    
    
    double R_A=0.03, R_S=1.5, RD_S=40.0;
    double A_LAT_MAX = 11.0; 

    // 인코스 칼치기 세이프티 마진
    double CAR_LEN  = 0.35;  
    double CAR_W    = 0.20;  
    double COLL_R   = 0.22;  
    double SAFETY_R = 0.10;  

    double Q_COLL      = 3000.0; 
    double Q_SAFETY    = 1000.0;  
    double Q_PROGRESS  = 50.0;    
    double Q_LOOP_KILL = 35000.0; 

    // Heading Stabilizer: FTG-style final heading stabilization injected into MPPI yaw target
    double HEADING_GAP_ALPHA      = 2.0;   // local heading weight ~= alpha / d_min
    double HEADING_MIN_DIST       = 0.35;  // minimum distance used in weighting [m]
    double HEADING_INFLUENCE_DIST = 6.5;   // local heading fades out beyond this [m]
    double HEADING_LPF_ALPHA      = 0.28;  // stable heading low-pass filter
    double HEADING_RATE_LIMIT     = 2.4;   // stable heading slew-rate limit [rad/s]
    double HEADING_DEADBAND       = 0.012; // tiny heading target suppression [rad]
    double HEADING_MAX_REL        = 1.10;  // clamp vehicle-relative target heading [rad]
    double STABLE_YAW_MIX_NEAR    = 0.75;  // horizon front: stable heading ratio
    double STABLE_YAW_MIX_FAR     = 0.15;  // horizon back: stable heading ratio
    double LOCAL_HEADING_PATH_BIAS = 0.55; // free-space angle still prefers path heading
};

class MPPINode : public rclcpp::Node {
public:
    MPPINode(): Node("mpc_node") {
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ego_racecar/odom",1,std::bind(&MPPINode::odom_cb,this,std::placeholders::_1));
        scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan",1,std::bind(&MPPINode::scan_cb,this,std::placeholders::_1));
        drive_pub_= create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("/drive",1);
        wp_pub_   = create_publisher<visualization_msgs::msg::Marker>("/waypoints_marker",1);
        ref_pub_  = create_publisher<visualization_msgs::msg::Marker>("/ref_path",1);
        pred_pub_ = create_publisher<visualization_msgs::msg::Marker>("/pred_path",1);
        cand_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/candidate_paths",1);
        wp_timer_ = create_wall_timer(2s,std::bind(&MPPINode::pub_waypoints,this));

        configure_heading_stabilizer();
        load_wps();
        u_a_.assign(cfg_.TK,0); u_s_.assign(cfg_.TK,0);
        std::random_device rd; gen_.seed(rd());

        RCLCPP_INFO(get_logger(),"MPPI Curvature-Adaptive Mode Ready.");
    }

private:
    Config cfg_;
    mpc::HeadingStabilizer heading_stabilizer_;
    double stable_heading_rel_ = 0.0;
    double local_heading_rel_  = 0.0;
    double path_heading_rel_   = 0.0;
    Eigen::MatrixXd wps_;   
    std::vector<double> wp_s_;
    double total_s_=0;

    double last_a_=0, last_s_=0, s_pub_=0;
    double dist_front_=10, dist_left_=10, dist_right_=10;
    double cur_x_=0, cur_y_=0, cur_yaw_=0;
    int    wp_idx_=-1;
    int    dead_cnt_=0;
    double log_cte_=0, log_eyaw_=0;

    float scan_angle_min_=0, scan_inc_=0;
    std::vector<float> scan_ranges_;  

    std::vector<double> u_a_, u_s_;
    std::mt19937 gen_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr wp_pub_,ref_pub_,pred_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cand_pub_;
    rclcpp::TimerBase::SharedPtr wp_timer_;

    void configure_heading_stabilizer() {
        mpc::HeadingStabilizerConfig hcfg;
        hcfg.gap_alpha          = cfg_.HEADING_GAP_ALPHA;
        hcfg.min_distance       = cfg_.HEADING_MIN_DIST;
        hcfg.influence_distance = cfg_.HEADING_INFLUENCE_DIST;
        hcfg.lpf_alpha          = cfg_.HEADING_LPF_ALPHA;
        hcfg.rate_limit         = cfg_.HEADING_RATE_LIMIT;
        hcfg.deadband           = cfg_.HEADING_DEADBAND;
        hcfg.max_heading        = cfg_.HEADING_MAX_REL;
        hcfg.mix_near           = cfg_.STABLE_YAW_MIX_NEAR;
        hcfg.mix_far            = cfg_.STABLE_YAW_MIX_FAR;
        heading_stabilizer_.setConfig(hcfg);
    }

    /**
     * Compute a vehicle-relative local heading candidate from LiDAR free space.
     *
     * This is not a full FTG planner. It only extracts the stable-heading idea:
     * choose a locally safe/free direction, then let HeadingStabilizer blend it with
     * the waypoint/path heading using the FTG-style distance weight.
     */
    double compute_local_heading_rel(double path_heading_rel) const {
        if (scan_ranges_.empty() || std::abs(scan_inc_) < 1e-9) {
            return path_heading_rel;
        }

        const int nb = static_cast<int>(scan_ranges_.size());
        double best_score = -1e18;
        double best_angle = path_heading_rel;

        const double fov = M_PI * 0.5;  // search ±90 deg in vehicle frame
        const double max_r = cfg_.HEADING_INFLUENCE_DIST;

        for (int i = 0; i < nb; i += 2) {
            float rr = scan_ranges_[i];
            if (!std::isfinite(rr) || rr <= 0.0f) continue;

            double ang = scan_angle_min_ + i * scan_inc_;
            if (ang < -fov || ang > fov) continue;

            double forward = std::cos(ang);
            if (forward < 0.05) continue;

            double r = std::clamp(static_cast<double>(rr), 0.0, max_r);
            double path_err = wrap_pi(ang - path_heading_rel);

            // Prefer open distance, forward progress, and directions close to the path heading.
            double score = r
                         + 1.25 * forward
                         - cfg_.LOCAL_HEADING_PATH_BIAS * path_err * path_err;

            // If one side is very close, bias slightly away from that side.
            if (dist_left_ < 0.45 && ang > 0.0) score -= (0.45 - dist_left_) * 3.0;
            if (dist_right_ < 0.45 && ang < 0.0) score -= (0.45 - dist_right_) * 3.0;

            if (score > best_score) {
                best_score = score;
                best_angle = ang;
            }
        }

        return std::clamp(wrap_pi(best_angle), -cfg_.HEADING_MAX_REL, cfg_.HEADING_MAX_REL);
    }

    void update_stable_heading_target(const Eigen::Vector4d& x0, const Eigen::MatrixXd& ref) {
        const int look_idx = std::min(3, cfg_.TK);
        path_heading_rel_ = wrap_pi(ref(YAW, look_idx) - x0(YAW));
        local_heading_rel_ = compute_local_heading_rel(path_heading_rel_);
        stable_heading_rel_ = heading_stabilizer_.update(
            path_heading_rel_,
            local_heading_rel_,
            dist_front_,
            x0(V),
            cfg_.DT
        );
    }

    void scan_cb(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        scan_angle_min_ = msg->angle_min;
        scan_inc_       = msg->angle_increment;
        scan_ranges_    = msg->ranges;

        int nb=msg->ranges.size(), mid=nb/2;
        dist_front_=10;
        int hw=std::max(1,(int)(0.14/scan_inc_));
        for(int i=mid-hw;i<=mid+hw;i++){
            if(i<0||i>=nb)continue;
            float r=msg->ranges[i];
            if(std::isfinite(r)&&r>msg->range_min&&r<10)
                dist_front_=std::min(dist_front_,(double)r);
        }

        dist_left_=dist_right_=10;
        int l0=mid+(int)(M_PI/3/scan_inc_), l1=mid+(int)(2*M_PI/3/scan_inc_);
        int r0=mid-(int)(2*M_PI/3/scan_inc_), r1=mid-(int)(M_PI/3/scan_inc_);
        for(int i=l0;i<=l1&&i<nb;i++){float r=msg->ranges[i];if(std::isfinite(r)&&r>msg->range_min&&r<5)dist_left_=std::min(dist_left_,(double)r);}
        for(int i=r0;i<=r1&&i>=0;i++){float r=msg->ranges[i];if(std::isfinite(r)&&r>msg->range_min&&r<5)dist_right_=std::min(dist_right_,(double)r);}
    }

    double get_proximity_penalty(double px, double py, double hyaw, bool& is_collided) {
        double dx=px-cur_x_, dy=py-cur_y_;
        double lx= std::cos(cur_yaw_)*dx + std::sin(cur_yaw_)*dy;
        double ly=-std::sin(cur_yaw_)*dx + std::cos(cur_yaw_)*dy;

        if(scan_ranges_.empty()) return 0.0;
        int nb=scan_ranges_.size();

        const double R2 = cfg_.COLL_R * cfg_.COLL_R;
        const double S  = cfg_.COLL_R + cfg_.SAFETY_R;
        const double S2 = S * S;

        struct Pt{double x,y;};
        Pt pts[5]={
            {lx,        ly},
            {lx+cfg_.CAR_LEN*std::cos(hyaw-cur_yaw_), ly+cfg_.CAR_LEN*std::sin(hyaw-cur_yaw_)},
            {lx-cfg_.CAR_LEN*std::cos(hyaw-cur_yaw_), ly-cfg_.CAR_LEN*std::sin(hyaw-cur_yaw_)},
            {lx+cfg_.CAR_LEN*std::cos(hyaw-cur_yaw_)-cfg_.CAR_W*std::sin(hyaw-cur_yaw_),
             ly+cfg_.CAR_LEN*std::sin(hyaw-cur_yaw_)+cfg_.CAR_W*std::cos(hyaw-cur_yaw_)},
            {lx+cfg_.CAR_LEN*std::cos(hyaw-cur_yaw_)+cfg_.CAR_W*std::sin(hyaw-cur_yaw_),
             ly+cfg_.CAR_LEN*std::sin(hyaw-cur_yaw_)-cfg_.CAR_W*std::cos(hyaw-cur_yaw_)},
        };

        double total_penalty = 0.0;

        for(const auto&p:pts){
            double dist_sq_from_origin=p.x*p.x+p.y*p.y;
            double ang=std::atan2(p.y,p.x);
            int idx=(int)std::round((ang-scan_angle_min_)/scan_inc_);
            
            for(int di=-3;di<=3;di++){
                int ii=idx+di;
                if(ii<0||ii>=nb)continue;
                float rr=scan_ranges_[ii];
                if(!std::isfinite(rr)||rr>8.0f)continue;
                double bang=scan_angle_min_+ii*scan_inc_;
                double ox=rr*std::cos(bang), oy=rr*std::sin(bang);
                double ex=ox-p.x, ey=oy-p.y;
                double dist_sq = ex*ex+ey*ey;
                
                if(dist_sq < R2) {
                    is_collided = true;
                    total_penalty += cfg_.Q_COLL;
                } else if(dist_sq < S2) {
                    double dist = std::sqrt(dist_sq);
                    double overlap = S - dist;
                    total_penalty += cfg_.Q_SAFETY * overlap * overlap;
                }
            }

            double r_to_pt=std::sqrt(dist_sq_from_origin);
            double ang_pt=std::atan2(p.y,p.x);
            int idx_pt=(int)std::round((ang_pt-scan_angle_min_)/scan_inc_);
            if(idx_pt>=0&&idx_pt<nb){
                float rr=scan_ranges_[idx_pt];
                if(std::isfinite(rr)){
                    if(rr < r_to_pt + cfg_.COLL_R) {
                        is_collided = true;
                        total_penalty += cfg_.Q_COLL;
                    } else if(rr < r_to_pt + S) {
                        double overlap = (r_to_pt + S) - rr;
                        total_penalty += cfg_.Q_SAFETY * overlap * overlap;
                    }
                }
            }
        }
        return total_penalty;
    }

    void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg){
        if(wps_.cols()==0)return;
        auto t0=std::chrono::high_resolution_clock::now();

        Eigen::Vector4d x0;
        x0(X)=msg->pose.pose.position.x;
        x0(Y)=msg->pose.pose.position.y;
        x0(V)=msg->twist.twist.linear.x;
        auto&q=msg->pose.pose.orientation;
        x0(YAW)=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));

        cur_x_=x0(X); cur_y_=msg->pose.pose.position.y; cur_yaw_=x0(YAW);

        const double TAU=0.05;
        x0(X)  +=x0(V)*std::cos(x0(YAW))*TAU;
        x0(Y)  +=x0(V)*std::sin(x0(YAW))*TAU;
        x0(YAW)+=x0(V)*std::tan(last_s_)/cfg_.WB*TAU;
        x0(YAW) =wrap_pi(x0(YAW));
        x0(V)   =std::clamp(x0(V)+last_a_*TAU,cfg_.MIN_V,cfg_.MAX_V);

        get_wp_idx(x0);
        Eigen::MatrixXd ref=get_ref(x0);
        update_stable_heading_target(x0, ref);
        const double stable_heading_snapshot = stable_heading_rel_;

        for(int t=0;t<cfg_.TK-1;t++){u_a_[t]=u_a_[t+1];u_s_[t]=u_s_[t+1];}
        u_a_[cfg_.TK-1]=u_s_[cfg_.TK-1]=0;

        std::normal_distribution<double> da(0,cfg_.NOISE_A), ds(0,cfg_.NOISE_STEER);

        int K=cfg_.K, TK=cfg_.TK;
        std::vector<double> costs(K,0);
        std::vector<std::vector<double>> na(K,std::vector<double>(TK));
        std::vector<std::vector<double>> nsd(K,std::vector<double>(TK));
        std::vector<Eigen::MatrixXd> rolls(K,Eigen::MatrixXd(4,TK+1));
        std::vector<bool> coll(K,false);
        double min_cost=1e9;

        for(int k=0;k<K;k++){
            double current_na = 0.0;
            double current_nsd = 0.0;
            for(int t=0;t<TK;t++){
                double raw_a = da(gen_);
                double raw_s = ds(gen_);
                current_na  = 0.50 * current_na  + 0.50 * raw_a;
                current_nsd = 0.65 * current_nsd + 0.35 * raw_s; 
                na[k][t] = current_na;
                nsd[k][t] = current_nsd;
            }
        }

        #pragma omp parallel for schedule(static)
        for(int k=0;k<K;k++){
            Eigen::Vector4d st=x0;
            rolls[k].col(0)=st;
            double cost=0, prev_us=s_pub_;

            for(int t=0;t<TK;t++){
                double ua=std::clamp(u_a_[t]+na[k][t],-cfg_.MAX_A,cfg_.MAX_A);
                double us=std::clamp(u_s_[t]+nsd[k][t],-cfg_.MAX_STEER,cfg_.MAX_STEER);

                st(X)  +=st(V)*std::cos(st(YAW))*cfg_.DT;
                st(Y)  +=st(V)*std::sin(st(YAW))*cfg_.DT;
                st(YAW)+=st(V)*std::tan(us)/cfg_.WB*cfg_.DT;
                st(YAW) =wrap_pi(st(YAW));
                st(V)  +=ua*cfg_.DT;
                st(V)   =std::clamp(st(V),cfg_.MIN_V,cfg_.MAX_V);
                rolls[k].col(t+1)=st;

                bool is_collided = false;
                double safety_penalty = get_proximity_penalty(st(X),st(Y),st(YAW), is_collided);
                cost += safety_penalty * (2.0 * (TK - t) / (double)TK);

                if(is_collided){
                    cost += 1e5 * (TK - t);
                    coll[k] = true; 
                    break;
                }

                double dx=st(X)-ref(X,t+1), dy=st(Y)-ref(Y,t+1);
                double ry_path=ref(YAW,t+1);

                // CTE stays tied to the geometric reference path.
                double cte=-std::sin(ry_path)*dx+std::cos(ry_path)*dy;

                // Yaw target is stabilized: near horizon follows stable final heading,
                // far horizon gradually returns to the waypoint yaw.
                double horizon_ratio = (TK > 1) ? static_cast<double>(t) / static_cast<double>(TK - 1) : 0.0;
                double stable_yaw_world = wrap_pi(x0(YAW) + stable_heading_snapshot);
                double mix = cfg_.STABLE_YAW_MIX_NEAR + (cfg_.STABLE_YAW_MIX_FAR - cfg_.STABLE_YAW_MIX_NEAR) * horizon_ratio;
                double ry = mpc::HeadingStabilizer::blendAngle(ry_path, stable_yaw_world, 1.0 - mix, mix);

                // Use reference velocity profile generated from waypoint curvature.
                double ev=st(V)-ref(V,t+1); 
                double ey=wrap_pi(st(YAW)-ry);

                if (std::abs(ey) > M_PI * 0.5) {
                    cost += cfg_.Q_LOOP_KILL * (TK - t);
                }

                double progress_reward = st(V) * std::cos(ey);

                cost+=cfg_.Q_CTE*cte*cte
                     +cfg_.Q_V*ev*ev+cfg_.Q_YAW*ey*ey
                     +cfg_.R_A*ua*ua+cfg_.R_S*us*us
                     +cfg_.RD_S*(us-prev_us)*(us-prev_us)
                     -cfg_.Q_PROGRESS * progress_reward; 
                     
                prev_us=us;
            }
            costs[k]=cost;
        }

        int valid_count = 0;
        for(int k=0;k<K;k++){
            if(!coll[k]) {
                valid_count++;
                if(costs[k] < min_cost) min_cost=costs[k];
            }
        }

        bool dead=(min_cost>=1e9);
        if(dead){
            ++dead_cnt_;
            for(int k=0;k<K;k++)min_cost=std::min(min_cost,costs[k]);
            if(dead_cnt_>=2){for(auto&v:u_s_)v*=0.5;}
        } else {
            if(dead_cnt_>0){for(auto&v:u_s_)v*=0.7;}
            dead_cnt_=0;
        }

        double sum_w=0;
        std::vector<double> w(K,0);
        for(int k=0;k<K;k++){
            if(coll[k]&&!dead)continue;
            w[k]=std::exp(-(costs[k]-min_cost)/cfg_.LAMBDA);
            sum_w+=w[k];
        }

        std::vector<double> rs(TK,s_pub_);
        for(int t=0;t<TK;t++){
            double sa=0,ss=0;
            for(int k=0;k<K;k++){sa+=w[k]*na[k][t];ss+=w[k]*nsd[k][t];}
            if(sum_w>1e-8){
                u_a_[t]=std::clamp(u_a_[t]+sa/sum_w,-cfg_.MAX_A,cfg_.MAX_A);
                rs[t]  =std::clamp(u_s_[t]+ss/sum_w,-cfg_.MAX_STEER,cfg_.MAX_STEER);
                if(dead)u_a_[t]=-cfg_.MAX_A;
            } else {
                rs[t]=s_pub_; u_a_[t]=-cfg_.MAX_A;
            }
        }

        u_s_[0]=rs[0];
        for(int t=1;t<TK;t++)
            u_s_[t]=(t==TK-1)?(rs[t-1]+rs[t])*0.5:(rs[t-1]+2*rs[t]+rs[t+1])*0.25;

        double steer_mppi=u_s_[0];
        double opt_steer;
        if(dead){
            double lat_sum=0,lat_w=0;
            if(!scan_ranges_.empty()){
                int nb=scan_ranges_.size();
                for(int i=0;i<nb;i+=2){
                    float r=scan_ranges_[i];
                    if(!std::isfinite(r)||r>3.0f)continue;
                    double ang=scan_angle_min_+i*scan_inc_;
                    double lx_=r*std::cos(ang), ly_=r*std::sin(ang);
                    if(lx_<0.05)continue;  
                    double ww=1.0/(lx_*lx_+0.01);
                    lat_sum+=ww*ly_; lat_w+=ww;
                }
            }
            if(lat_w>1e-6){
                double lat_c=lat_sum/lat_w;
                opt_steer=-std::copysign(cfg_.MAX_STEER,lat_c);
            } else {
                opt_steer=-std::copysign(cfg_.MAX_STEER,s_pub_);
            }
            s_pub_=opt_steer;  
        } else {
            const double RL=cfg_.MAX_STEER*0.5;
            steer_mppi=std::clamp(steer_mppi,s_pub_-RL,s_pub_+RL);
            const double A=0.65; 
            opt_steer=A*steer_mppi+(1-A)*s_pub_;
            s_pub_=opt_steer;
        }
        opt_steer=std::clamp(opt_steer,-cfg_.MAX_STEER,cfg_.MAX_STEER);

        double double_v_now = x0(V);
        double spd=x0(V)+u_a_[0]*cfg_.DT;
        {
            double bt=double_v_now*double_v_now/(2*cfg_.MAX_A)+double_v_now*0.08;
            bt=std::max(bt,0.7);
            if(dist_front_<bt){
                double ratio=std::clamp((dist_front_-0.28)/std::max(bt-0.28,0.01),0.0,1.0);
                spd=std::min(spd,double_v_now*ratio);
            }
            if(dist_front_<0.32)spd=cfg_.MIN_V;
        }
        spd=std::clamp(spd,cfg_.MIN_V,cfg_.MAX_V);

        ackermann_msgs::msg::AckermannDriveStamped d;
        d.header.stamp=now();
        d.drive.speed=spd; d.drive.steering_angle=opt_steer;
        drive_pub_->publish(d);

        last_a_=u_a_[0]; last_s_=u_s_[0];

        double ms=std::chrono::duration<double,std::milli>(
            std::chrono::high_resolution_clock::now()-t0).count();
        
        RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),200,
            "[WP%5d] V=%4.1f Str=%+5.1f° CTE=%+.2f Head(path/local/stable)=%+.1f/%+.1f/%+.1f° Valid=%d/%d Cost=%.0f %s%.1fms",
            wp_idx_,spd,opt_steer*180/M_PI,log_cte_,
            path_heading_rel_*180.0/M_PI,local_heading_rel_*180.0/M_PI,stable_heading_rel_*180.0/M_PI,
            valid_count,cfg_.K,min_cost,dead?"DEAD ":"",ms);

        Eigen::MatrixXd pred(4,TK+1);
        Eigen::Vector4d ss=x0; pred.col(0)=ss;
        for(int t=0;t<TK;t++){
            ss(X)+=ss(V)*std::cos(ss(YAW))*cfg_.DT;
            ss(Y)+=ss(V)*std::sin(ss(YAW))*cfg_.DT;
            ss(YAW)+=ss(V)*std::tan(u_s_[t])/cfg_.WB*cfg_.DT;
            ss(V)+=u_a_[t]*cfg_.DT;
            pred.col(t+1)=ss;
        }
        pub_cand(rolls,w,coll); pub_ref(ref); pub_pred(pred);
    }

    void get_wp_idx(const Eigen::Vector4d& x0){
        int N=wps_.cols();
        int best=-1; double bd=1e9;
        if(wp_idx_<0){
            for(int i=0;i<N;i++){
                double d=std::hypot(wps_(X,i)-x0(X),wps_(Y,i)-x0(Y));
                if(d<bd){bd=d;best=i;}
            }
        } else if(dead_cnt_>0){
            for(int i=-10;i<=10;i++){
                int idx=(wp_idx_+i+N)%N;
                double d=std::hypot(wps_(X,idx)-x0(X),wps_(Y,idx)-x0(Y));
                if(d<bd){bd=d;best=idx;}
            }
        } else {
            for(int i=0;i<=40;i++){
                int idx=(wp_idx_+i)%N;
                double d=std::hypot(wps_(X,idx)-x0(X),wps_(Y,idx)-x0(Y));
                if(d<bd){bd=d;best=idx;}
            }
            if(bd > 1.5) {
                bd = 1e9;
                for(int i=0;i<N;i++){
                    double d=std::hypot(wps_(X,i)-x0(X),wps_(Y,i)-x0(Y));
                    if(d<bd){bd=d;best=i;}
                }
            }
        }
        wp_idx_=best;
        double dx=x0(X)-wps_(X,best), dy=x0(Y)-wps_(Y,best);
        double ry=wps_(YAW,best);
        log_cte_ =-std::sin(ry)*dx+std::cos(ry)*dy;
        log_eyaw_=wrap_pi(x0(YAW)-ry);
    }

    Eigen::MatrixXd get_ref(const Eigen::Vector4d& x0){
        int N=wps_.cols(), TK=cfg_.TK;
        Eigen::MatrixXd ref(4,TK+1);
        double s0=wp_s_[wp_idx_];
        
        double vp=std::clamp(std::min(x0(V), wps_(V, wp_idx_)), 1.5, cfg_.MAX_V);
        double py=x0(YAW);
        for(int k=0;k<=TK;k++){
            double ts=std::fmod(s0+vp*k*cfg_.DT,total_s_);
            if(ts<0)ts+=total_s_;
            auto it=std::lower_bound(wp_s_.begin(),wp_s_.end(),ts);
            int hi=std::distance(wp_s_.begin(),it)%N, lo=(hi-1+N)%N;
            double ds=wp_s_[hi]-wp_s_[lo]; if(ds<0)ds+=total_s_;
            double df=ts-wp_s_[lo];
            if(df<-total_s_/2)df+=total_s_; else if(df>total_s_/2)df-=total_s_;
            double r=(ds>1e-6)?std::clamp(df/ds,0.0,1.0):0.0;
            ref(X,k)=wps_(X,lo)+r*(wps_(X,hi)-wps_(X,lo));
            ref(Y,k)=wps_(Y,lo)+r*(wps_(Y,hi)-wps_(Y,lo));
            ref(V,k)=wps_(V,lo)+r*(wps_(V,hi)-wps_(V,lo)); 
            double dyw=wrap_pi(wps_(YAW,hi)-wps_(YAW,lo));
            ref(YAW,k)=py+wrap_pi(wps_(YAW,lo)+r*dyw-py);
            py=ref(YAW,k);
        }
        return ref;
    }

    void load_wps(){
        std::string pkg;
        try{pkg=ament_index_cpp::get_package_share_directory("mpc");}catch(...){return;}
        std::ifstream f(pkg+"/data/square_trajectory.csv");
        if(!f)return;

        std::vector<double> xs,ys;
        for(std::string line;std::getline(f,line);){
            if(line.empty()||line[0]=='#')continue;
            std::stringstream ss(line); std::string tok; std::vector<double> row;
            while(std::getline(ss,tok,','))try{row.push_back(std::stod(tok));}catch(...){}
            if(row.size()>=2){xs.push_back(row[0]);ys.push_back(row[1]);}
        }

        int N=xs.size();
        if(N < 2){
            RCLCPP_ERROR(get_logger(), "Waypoint file has fewer than 2 points. Check data/square_trajectory.csv");
            wps_.resize(4,0);
            return;
        }
        wps_=Eigen::MatrixXd(4,N); wp_s_.resize(N); wp_s_[0]=0;
        Eigen::VectorXd raw_yaw(N);
        for(int i=0;i<N;i++){
            int j=(i+1)%N;
            raw_yaw(i)=std::atan2(ys[j]-ys[i],xs[j]-xs[i]);
            if(i>0)wp_s_[i]=wp_s_[i-1]+std::hypot(xs[i]-xs[i-1],ys[i]-ys[i-1]);
        }
        total_s_=wp_s_.back()+std::hypot(xs[0]-xs.back(),ys[0]-ys.back());

        for(int i=0;i<N;i++){
            double sc=0,cc=0;
            for(int k=-5;k<=5;k++){int idx=(i+k+N)%N;sc+=std::sin(raw_yaw(idx));cc+=std::cos(raw_yaw(idx));}
            wps_(X,i)=xs[i]; wps_(Y,i)=ys[i]; wps_(YAW,i)=std::atan2(sc,cc);
        }

        for(int i=0;i<N;i++){
            int jf=i; double df=0;
            while(df<1){jf=(jf+1)%N;df+=std::hypot(wps_(X,jf)-wps_(X,(jf-1+N)%N),wps_(Y,jf)-wps_(Y,(jf-1+N)%N));}
            double kappa=std::abs(wrap_pi(wps_(YAW,jf)-wps_(YAW,i)))/std::max(df,0.01);
            wps_(V,i)=std::clamp(std::sqrt(cfg_.A_LAT_MAX/std::max(kappa,0.01)),cfg_.MIN_V,cfg_.MAX_V);
        }
        double DECEL=cfg_.MAX_A*0.9;
        for(int p=0;p<3;p++)for(int i=N-1;i>=0;i--){
            int nxt=(i+1)%N; double ds=wp_s_[nxt]-wp_s_[i]; if(ds<0)ds+=total_s_;
            double vm=std::sqrt(wps_(V,nxt)*wps_(V,nxt)+2*DECEL*ds);
            if(vm<wps_(V,i))wps_(V,i)=vm;
        }
        for(int p=0;p<3;p++)for(int i=0;i<N;i++){
            int nxt=(i+1)%N; double ds=wp_s_[nxt]-wp_s_[i]; if(ds<0)ds+=total_s_;
            double vm=std::sqrt(wps_(V,i)*wps_(V,i)+2*DECEL*ds);
            if(vm<wps_(V,nxt))wps_(V,nxt)=std::min(wps_(V,nxt),vm);
        }
        RCLCPP_INFO(get_logger(),"WPs=%d arc=%.1fm v=[%.1f,%.1f]",
            N,total_s_,wps_.row(V).minCoeff(),wps_.row(V).maxCoeff());
    }

    void pub_cand(const std::vector<Eigen::MatrixXd>&rolls,
                  const std::vector<double>&w,
                  const std::vector<bool>&coll){
        visualization_msgs::msg::MarkerArray ma;
        {visualization_msgs::msg::Marker d;d.header.frame_id="map";d.header.stamp=now();d.ns="c";d.action=3;ma.markers.push_back(d);}
        std::vector<int> idx(cfg_.K); std::iota(idx.begin(),idx.end(),0);
        int show_n = std::min(60, cfg_.K);
        if(show_n > 0){
            std::partial_sort(idx.begin(),idx.begin()+show_n,idx.end(),[&](int a,int b){return w[a]>w[b];});
        }
        int id=0;
        for(int ki:idx){
            if(id>=show_n)break;
            visualization_msgs::msg::Marker m;
            m.header.frame_id="map";m.header.stamp=now();m.ns="c";m.id=id++;m.type=4;m.action=0;
            if(coll[ki]){m.scale.x=0.01;m.color.r=1;m.color.a=0.15;}
            else{float a=std::clamp((float)(w[ki]*30),0.05f,0.9f);m.scale.x=(a>0.5f)?0.05f:0.015f;m.color.g=0.9;m.color.b=1;m.color.a=a;}
            for(int t=0;t<=cfg_.TK;t++){geometry_msgs::msg::Point p;p.x=rolls[ki](X,t);p.y=rolls[ki](Y,t);p.z=0.05;m.points.push_back(p);}
            ma.markers.push_back(m);
        }
        cand_pub_->publish(ma);
    }
    
    // ── 이 함수 내 스케일 파라미터를 0.05에서 0.18로 확대 변경 완료 ──
    void pub_waypoints(){
        visualization_msgs::msg::Marker m;m.header.frame_id="map";m.header.stamp=now();m.ns="w";m.type=8;m.action=0;
        m.scale.x=m.scale.y=0.18;m.color.r=1;m.color.a=1;
        for(int i=0;i<wps_.cols();i++){geometry_msgs::msg::Point p;p.x=wps_(X,i);p.y=wps_(Y,i);m.points.push_back(p);}
        wp_pub_->publish(m);
    }
    void pub_ref(const Eigen::MatrixXd&ref){
        visualization_msgs::msg::Marker m;m.header.frame_id="map";m.header.stamp=now();m.ns="r";m.type=4;m.action=0;m.scale.x=0.06;
        m.color.r=1;m.color.g=0.2;m.color.b=0.8;m.color.a=0.7;
        for(int k=0;k<=cfg_.TK;k++){geometry_msgs::msg::Point p;p.x=ref(X,k);p.y=ref(Y,k);p.z=0.1;m.points.push_back(p);}
        ref_pub_->publish(m);
    }
    void pub_pred(const Eigen::MatrixXd&pred){
        visualization_msgs::msg::Marker m;m.header.frame_id="map";m.header.stamp=now();m.ns="p";m.type=4;m.action=0;m.scale.x=0.10;
        m.color.g=1;m.color.a=1;
        for(int k=0;k<=cfg_.TK;k++){geometry_msgs::msg::Point p;p.x=pred(X,k);p.y=pred(Y,k);p.z=0.2;m.points.push_back(p);}
        pred_pub_->publish(m);
    }
};

int main(int argc,char**argv){
    rclcpp::init(argc,argv);
    rclcpp::spin(std::make_shared<MPPINode>());
    rclcpp::shutdown();
    return 0;
}