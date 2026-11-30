#pragma once
// SuperMimicRef.h — SuperMimic 정책이 따라갈 «참조 열» 과 goal 관측 640칸. 순수 헤더(Eigen 만) — 단위시험 가능.
//
// # 학습 쪽 원장 (supermimic repo, 브랜치 dr_ext)
//   representations.py  NUM_GOAL_FRAMES = 10 · GOAL_FRAME_STRIDE = 5
//     goal_window_indices   idx_i = min(t + 5 i, 클립 마지막 프레임)          (i = 0 … 9)
//     motion_goal_window    프레임마다 [joint_pos 29, joint_vel 29]            → 580
//     assemble_anchor_window  rel = quat_inv(로봇 골반) * 참조 골반 → 회전행렬의 앞 두 열을
//                             행 우선으로 [m00 m01 m10 m11 m20 m21]             → 60
//   actor goal = [580, 60] (rel_pos 30칸은 world model 전용이라 actor 에 없다)
//
// # 여기서 하는 일
//   Stream = 50 Hz 프레임 열(관절 각 · 관절 속도 · 골반 자세). 제어기가 «지금 자세 → 클립 첫 프레임» 이음 구간,
//   클립 구간, 끝 자세 유지 꼬리를 이어 붙여 만든다. 정책 틱마다 인덱스가 1 씩 가고 끝에서 멈춘다
//   (학습의 «클립 끝에서 창을 자른다» 와 같은 꼴).
//   🔴 골반 자세는 월드 기준이다. 클립을 붙일 때 «클립 첫 프레임의 yaw» 를 «지금 참조의 yaw» 에 맞춘다(align).
//      yaw 추출은 몸이 선 프레임에서만 믿을 수 있다 — 구간 시작은 선 자세여야 한다.
#include <eigen3/Eigen/Dense>
#include <eigen3/Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace g1 {
namespace smimic {

inline constexpr int NJ = 29;
inline constexpr int GOAL_FRAMES = 10;
inline constexpr int GOAL_STRIDE = 5;
inline constexpr int GOAL_JOINT_DIM = GOAL_FRAMES * 2 * NJ;   // 580
inline constexpr int GOAL_ORI_DIM = GOAL_FRAMES * 6;          // 60
inline constexpr float DT = 0.02f;                            // 클립·정책 모두 50 Hz

struct Stream {
    std::vector<float> q, qd;               // n × 29
    std::vector<Eigen::Quaternionf> quat;   // n
    int n() const { return static_cast<int>(quat.size()); }
    void clear() { q.clear(); qd.clear(); quat.clear(); }
    void push(const float* q_, const float* qd_, const Eigen::Quaternionf& Q) {
        q.insert(q.end(), q_, q_ + NJ);
        qd.insert(qd.end(), qd_, qd_ + NJ);
        quat.push_back(Q.normalized());
    }
    const float* q_at(int i) const { return q.data() + static_cast<size_t>(i) * NJ; }
    const float* qd_at(int i) const { return qd.data() + static_cast<size_t>(i) * NJ; }
};

// yaw 만 남긴 회전 (공용 isaaclab::yawQuaternion 과 같은 식 — 시험이 이 헤더만으로 돌게 여기 둔다).
inline Eigen::Quaternionf yaw_only(const Eigen::Quaternionf& q) {
    const float yaw = std::atan2(2.0f * (q.w() * q.z() + q.x() * q.y()),
                                 1.0f - 2.0f * (q.y() * q.y() + q.z() * q.z()));
    return Eigen::Quaternionf(std::cos(0.5f * yaw), 0.0f, 0.0f, std::sin(0.5f * yaw));
}

// 골반 z 축이 월드 z 와 이루는 각 [rad].
inline float tilt_rad(const Eigen::Quaternionf& q) {
    const float c = 1.0f - 2.0f * (q.x() * q.x() + q.y() * q.y());
    return std::acos(std::clamp(c, -1.0f, 1.0f));
}

// 이음 구간 길이 [프레임]: 가장 많이 움직이는 관절이 평균 avg_speed [rad/s] 로 가도록, [min_s, max_s] 안에서.
inline int blend_frames(const float* q0, const float* q1, float min_s, float max_s, float avg_speed) {
    float dmax = 0.0f;
    for (int j = 0; j < NJ; ++j) dmax = std::max(dmax, std::fabs(q1[j] - q0[j]));
    const float t = std::clamp(dmax / std::max(avg_speed, 1e-3f), min_s, max_s);
    return std::max(1, static_cast<int>(std::ceil(t / DT)));
}

// (q0, Q0) → (q1, Q1) 을 최소 저크 곡선으로 frames 프레임에 걸쳐 잇는다. 시작 프레임은 싣지 않고 끝 프레임은 싣는다
// (끝 프레임 = 정확히 (q1, Q1), 속도 0). 관절 속도는 곡선의 해석 미분이다.
inline void append_blend(Stream& s, const float* q0, const Eigen::Quaternionf& Q0,
                         const float* q1, const Eigen::Quaternionf& Q1, int frames) {
    const float T = frames * DT;
    float q[NJ], qd[NJ];
    for (int k = 1; k <= frames; ++k) {
        const float u = static_cast<float>(k) / static_cast<float>(frames);
        const float a = u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);              // 10u³ − 15u⁴ + 6u⁵
        const float da = (30.0f * u * u - 60.0f * u * u * u + 30.0f * u * u * u * u) / T;
        for (int j = 0; j < NJ; ++j) {
            q[j] = q0[j] + a * (q1[j] - q0[j]);
            qd[j] = da * (q1[j] - q0[j]);
        }
        s.push(q, qd, Q0.slerp(a, Q1));
    }
}

// 클립 프레임 [f0, f1) 을 붙인다. 골반 자세에는 align(월드 yaw 회전)을 앞에 곱한다.
inline void append_clip(Stream& s, const float* clip_q, const float* clip_qd,
                        const Eigen::Quaternionf* clip_quat, int f0, int f1,
                        const Eigen::Quaternionf& align) {
    for (int i = f0; i < f1; ++i)
        s.push(clip_q + static_cast<size_t>(i) * NJ, clip_qd + static_cast<size_t>(i) * NJ, align * clip_quat[i]);
}

// 마지막 자세를 속도 0 으로 한 프레임 더 싣는다 — 인덱스가 끝에서 멈추면 «그 자세로 서 있으라» 가 된다.
inline void append_hold(Stream& s) {
    if (s.n() == 0) return;
    float q[NJ], z[NJ];
    std::copy(s.q_at(s.n() - 1), s.q_at(s.n() - 1) + NJ, q);
    std::fill(z, z + NJ, 0.0f);
    const Eigen::Quaternionf Q = s.quat.back();
    s.push(q, z, Q);
}

// goal 640칸. k = 지금 프레임, robot_quat = 로봇 골반 자세(월드, IMU).
inline void goal(const Stream& s, int k, const Eigen::Quaternionf& robot_quat,
                 float* joint580, float* ori60) {
    const int last = s.n() - 1;
    const Eigen::Quaternionf inv = robot_quat.normalized().conjugate();
    for (int i = 0; i < GOAL_FRAMES; ++i) {
        const int idx = std::min(std::max(k, 0) + i * GOAL_STRIDE, last);
        std::copy(s.q_at(idx), s.q_at(idx) + NJ, joint580 + i * 2 * NJ);
        std::copy(s.qd_at(idx), s.qd_at(idx) + NJ, joint580 + i * 2 * NJ + NJ);
        // ⚠ Eigen 표현식을 auto 로 받지 않는다(임시 참조 → -O3 에서 UB). 구체 타입으로.
        const Eigen::Quaternionf rel = inv * s.quat[idx];
        const Eigen::Matrix3f m = rel.toRotationMatrix();
        float* o = ori60 + i * 6;
        o[0] = m(0, 0); o[1] = m(0, 1);
        o[2] = m(1, 0); o[3] = m(1, 1);
        o[4] = m(2, 0); o[5] = m(2, 1);
    }
}

}  // namespace smimic
}  // namespace g1
