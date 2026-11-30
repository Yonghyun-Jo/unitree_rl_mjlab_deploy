// test_supermimic_ref.cpp — SuperMimic goal 640칸이 학습 env 와 같은가 + 참조 열(이음 · 유지)의 성질.
//   g++ -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include -I/usr/include/eigen3 test_supermimic_ref.cpp -o /tmp/t && /tmp/t
#include "SuperMimicRef.h"
#include <cstdio>
#include "golden_supermimic_ref.inc"

using namespace g1::smimic;

static int g_fail = 0;
static void chk(bool c, const char* what) { std::printf("  %s %s\n", c ? "ok  " : "FAIL", what); if (!c) ++g_fail; }

static Stream stream_of(const SmimicCase& c, const Eigen::Quaternionf& align) {
  std::vector<Eigen::Quaternionf> quat;
  for (int i = 0; i < c.n; ++i) quat.emplace_back(c.quat[i][0], c.quat[i][1], c.quat[i][2], c.quat[i][3]);
  Stream s;
  append_clip(s, &c.q[0][0], &c.qd[0][0], quat.data(), 0, c.n, align);
  return s;
}

int main() {
  // ① goal: 학습 env 가 낸 값과 대조 (클립 끝에서 잘리는 줄 포함)
  double worst = 0.0; int bad = 0, clamped = 0;
  float gj[GOAL_JOINT_DIM], go[GOAL_ORI_DIM];
  for (int n = 0; n < kSmimicCaseN; ++n) {
    const SmimicCase& c = kSmimicCase[n];
    if (c.n < GOAL_STRIDE * (GOAL_FRAMES - 1) + 1) ++clamped;
    const Stream s = stream_of(c, Eigen::Quaternionf::Identity());
    const Eigen::Quaternionf robot(c.robot[0], c.robot[1], c.robot[2], c.robot[3]);
    goal(s, 0, robot, gj, go);
    for (int i = 0; i < GOAL_JOINT_DIM + GOAL_ORI_DIM; ++i) {
      const float v = i < GOAL_JOINT_DIM ? gj[i] : go[i - GOAL_JOINT_DIM];
      const double e = std::fabs(double(v) - double(c.goal[i]));
      if (e > worst) worst = e;
      if (e > 2e-5 && bad < 5) { std::printf("  case %d idx %d: cpp %.6f py %.6f\n", n, i, v, c.goal[i]); ++bad; }
    }
  }
  std::printf("[smimic golden] %d cases (끝에서 잘림 %d), worst %.2e\n", kSmimicCaseN, clamped, worst);
  chk(bad == 0, "goal 640칸: 학습 env 와 2e-5 안");
  chk(clamped >= 2, "클립 끝에서 창이 잘리는 줄이 골든에 있다");

  // ② yaw 정렬: 참조와 로봇을 같은 yaw 로 돌리면 goal 이 같다 (실기 IMU yaw 는 임의)
  {
    const SmimicCase& c = kSmimicCase[1];
    const Eigen::Quaternionf robot(c.robot[0], c.robot[1], c.robot[2], c.robot[3]);
    const Eigen::Quaternionf rz(Eigen::AngleAxisf(2.1f, Eigen::Vector3f::UnitZ()));
    float gj2[GOAL_JOINT_DIM], go2[GOAL_ORI_DIM];
    goal(stream_of(c, Eigen::Quaternionf::Identity()), 0, robot, gj, go);
    goal(stream_of(c, rz), 0, rz * robot, gj2, go2);
    double e = 0.0;
    for (int i = 0; i < GOAL_ORI_DIM; ++i) e = std::max(e, std::fabs(double(go[i]) - double(go2[i])));
    chk(e < 1e-5, "yaw 를 같이 돌리면 자세 60칸이 같다");
    const Eigen::Quaternionf y = yaw_only(rz * robot);
    chk(std::fabs(y.x()) < 1e-7f && std::fabs(y.y()) < 1e-7f, "yaw_only 는 z 축 회전만 남긴다");
  }

  // ③ 이음 구간: 끝 = 목표 그대로 · 속도 0 · 속도가 위치의 미분 · 길이 규칙
  {
    float q0[NJ], q1[NJ];
    for (int j = 0; j < NJ; ++j) { q0[j] = 0.01f * j; q1[j] = 0.5f - 0.03f * j; }
    const Eigen::Quaternionf Q0(Eigen::AngleAxisf(0.2f, Eigen::Vector3f::UnitY()));
    const Eigen::Quaternionf Q1(Eigen::AngleAxisf(0.7f, Eigen::Vector3f::UnitZ()));
    const int nf = blend_frames(q0, q1, 1.0f, 4.0f, 0.6f);
    float dmax = 0.0f;
    for (int j = 0; j < NJ; ++j) dmax = std::max(dmax, std::fabs(q1[j] - q0[j]));
    chk(nf == (int)std::ceil(std::clamp(dmax / 0.6f, 1.0f, 4.0f) / DT), "이음 길이 = 가장 큰 관절 차 / 평균 속도 ([1, 4] s)");
    chk(blend_frames(q0, q0, 1.0f, 4.0f, 0.6f) == 50, "차이가 0 이어도 최소 1 s");
    Stream s;
    append_blend(s, q0, Q0, q1, Q1, nf);
    chk(s.n() == nf, "이음 프레임 수");
    bool end_ok = true, vel_ok = true;
    float vmax = 0.0f;
    for (int j = 0; j < NJ; ++j) {
      end_ok = end_ok && std::fabs(s.q_at(nf - 1)[j] - q1[j]) < 1e-6f && std::fabs(s.qd_at(nf - 1)[j]) < 1e-5f;
      for (int k = 1; k < nf - 1; ++k) {
        const float fd = (s.q_at(k + 1)[j] - s.q_at(k - 1)[j]) / (2.0f * DT);
        vel_ok = vel_ok && std::fabs(fd - s.qd_at(k)[j]) < 2e-3f;
        vmax = std::max(vmax, std::fabs(s.qd_at(k)[j]));
      }
    }
    chk(end_ok, "이음 끝 = 목표 자세 그대로, 속도 0");
    chk(vel_ok, "이음 관절 속도 = 위치의 미분");
    chk(vmax < 1.875f * 0.6f + 0.05f, "이음 최고 속도 ≤ 평균 속도 × 1.875");
    chk(s.quat.back().angularDistance(Q1) < 1e-4f, "이음 끝 골반 자세 = 목표");
    // ④ 유지: 끝에서 인덱스를 더 밀어도 goal 은 «마지막 자세, 속도 0» 열 프레임
    append_hold(s);
    goal(s, s.n() + 1000, Q1, gj, go);
    bool hold_ok = true;
    for (int i = 0; i < GOAL_FRAMES; ++i)
      for (int j = 0; j < NJ; ++j)
        hold_ok = hold_ok && std::fabs(gj[i * 2 * NJ + j] - q1[j]) < 1e-6f && gj[i * 2 * NJ + NJ + j] == 0.0f;
    chk(hold_ok, "끝에서 멈추면 열 프레임이 전부 마지막 자세 · 속도 0");
    bool id_ok = true;
    for (int i = 0; i < GOAL_FRAMES; ++i)
      id_ok = id_ok && std::fabs(go[i * 6] - 1.0f) < 1e-5f && std::fabs(go[i * 6 + 3] - 1.0f) < 1e-5f
              && std::fabs(go[i * 6 + 1]) < 1e-5f && std::fabs(go[i * 6 + 2]) < 1e-5f;
    chk(id_ok, "로봇 자세 = 참조 자세면 자세 칸이 항등 [1 0 0 1 0 0]");
  }
  chk(std::fabs(tilt_rad(Eigen::Quaternionf(Eigen::AngleAxisf(0.9f, Eigen::Vector3f::UnitX()))) - 0.9f) < 1e-5f, "tilt_rad");
  return g_fail ? 1 : 0;
}
