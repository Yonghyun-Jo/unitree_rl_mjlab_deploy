# 정책 슬롯 원장

> 자동 생성 — `deploy/scripts/policy_slot.py index`. 손으로 고치지 말 것.

**활성** = 가중치가 repo 워킹트리에 있다(로봇에 보낼 수 있다).
**보관** = 가중치가 `/home/piene/experiments/_realrobot/center_g1/_policies` 에 있고 repo 엔 정체(`deploy.yaml`·`ONNX_META.json`)만 남았다.
`restore` 로 언제든 되살린다. **기록은 어느 쪽이든 git 에 남아 있다.**

| 슬롯 | 별칭 | 상태 | mode1 출처 | sim2sim | 실기 |
|---|---|---|---|---|---|
| `260828_v1_settle55k` | — | 보관 | 2026-08-27_13-15-29_s4_mode1_settle_graft_resume44k_to60k/model_55500.pt | 미실행 — 사용자가 확인 | 미실행 |
| `260828_v1b_minswing6` | — | 활성 | 2026-08-27_13-15-29_s4_mode1_settle_graft_resume44k_to60k/model_55500.pt | 통과 — com1 sim2sim 에서 사용자 확인 (2026-08-28). 표 진폭 eff 0.05~0.40 | 배포 완료 · 시험 대기 (2026-08-28 11:55) |
| `260828_v1c_minswing8` | — | 보관 | 2026-08-27_13-15-29_s4_mode1_settle_graft_resume44k_to60k/model_55500.pt | 미실행 — 사용자가 확인 | 배포 완료 · 시험 대기 (2026-08-28 11:55) |
| `260828_v2_settle_scratch35k` | — | 보관 | 2026-08-27_23-09-25_s4_mode1_settle_scratch_to60k/model_35500.pt | 미실행 — 사용자가 확인 | 미실행 |
| `260828_v2b_minswing6` | — | 보관 | 2026-08-27_23-09-25_s4_mode1_settle_scratch_to60k/model_35500.pt | 미실행 — v1b 에서 같은 코드경로가 통과했고, 여기선 ONNX 만 v2 로 다르다 | 배포 완료 · 시험 대기 (2026-08-28) |
| `260828_v2c_minswing8` | — | 보관 | 2026-08-27_23-09-25_s4_mode1_settle_scratch_to60k/model_35500.pt | 미실행 — v1b 에서 같은 코드경로가 통과했고, 여기선 ONNX 만 v2 로 다르다 | 배포 완료 · 시험 대기 (2026-08-28) |
| `260829_v1_ms8_noslip1_30k` | — | 보관 | 2026-08-28_12-08-17_s4_mode1_minswing8_noslip1_parallel1_scratch30k/model_29999.pt | ★★★★☆ 아주 깔끔하게 걷는데? 발이 좀 높은 느낌이 있긴 함. 근데 잘 걸음. 실기가 기대됨. (2026 | 실기 1회 · 최근 ★★☆☆☆ (09-01 16:24) |
| `260829_v2_ms6_fz2p5_30k` | — | 보관 | 2026-08-28_18-02-25_s4_mode1_minswing6_fz2p5_scratch30k/model_29999.pt | ★★★☆☆ 걸음 걸이 자체는 나쁘지 않은데 발을 조금 끌음. 저속일때... (2026-08-30) | 실기 1회 · 최근 ★★☆☆☆ (09-01 16:36) |
| `260829_v3_ms8_place2_30k` | — | 보관 | 2026-08-29_12-50-14_s4_mode1_ms8_place2_scratch30k/model_29999.pt | ★☆☆☆☆ 우선 멈췄을 때 발을 벌리라고 해놔서 좀 이상하게 여자 자세(?)로 다소곳하게 벌림. 이건 굳이  | 실기 1회 · 최근 ★☆☆☆☆ (09-01 16:56) |
| `260902_v1_cs_sep25_w4_30k` | — | 보관 | 2026-09-01_10-08-47_s4_mode1_cs_gate_yaw_sep25_w4_scratch30k/model_29999.pt | ★★★★☆ 아주 괜찮음. 발 너비를 0.25로 하니까 초반엔 넓은 것 처럼 보였는데 뭔가 기본 폴리시같음.  | 실기 1회 · 최근 ★★★☆☆ (09-03 13:34) |
| `260902_v2_cs_sep25_mu3_50k` | — | 보관 | 2026-09-02_10-12-05_s4_mode1_cs_sep25_mu3_resume30k_to50k/model_49998.pt | 미실행 — 사용자가 확인 | 실기 1회 · 최근 ★★★★☆ (09-03 13:36) |
| `260902_v3_cs_sep25_mu3_sc30k` | — | 보관 | 2026-09-02_09-01-21_s4_mode1_cs_sep25_mu3_scratch30k/model_29999.pt | ★★★★☆ 50k보다 시뮬레이션에서 완전히 깔끔한 느낌은 없지만 그래도 괜찮음. 실기 해보면 좋을듯. (20 | 실기 1회 · 최근 ★★★★☆ (09-03 13:39) |
| `260904_v1_standpose_70k` | — | 보관 | 2026-09-03_16-17-05_s4_mode1_standpose_com_resume50k_to70k/model_69997.pt | ★★★☆☆ 보행 동작 자체는 아주 좋은거 같은데 문제는 허리를 세우니까 (정지상태에서) 팔을 들게됨. 즉 허 | 실기 1회 · 최근 ★★★★☆ (09-07 14:07) |
| `260904_v2_v8up2_67k` | — | 보관 | 2026-09-04_11-07-04_s4_mode1_v8up2_standpose_resume50k_to70k/model_67000.pt | ★★★★☆ policy v2로 넣어볼것. 근데 내 생각엔 70k정도 하니까 좀 흐물거림. 과적합 느낌 (20 | 실기 1회 · 최근 ★★☆☆☆ (09-07 15:04) |
| `260904_v3_v8up2_sc60k` | — | 보관 | 2026-09-05_17-36-27_s4_mode1_v8up2_tilt10_place6_resume30k_to60k/model_59998.pt | ★★★★☆ 괜찮은거 같은데? 60k정도 더 생성기도 새로 학습하고 멈췄을 때도 허리 피게 해놓음. polic | 실기 1회 · 최근 ★★★☆☆ (09-07 15:07) |
| `260910_v1_gen9u3_noslip30_60k` | — | 활성 | 2026-09-09_14-28-23_s4_mode1_gen9u3_noslip30_resume30k_to60k/model_59999.pt | ★★★★☆ (2026-09-14) | 실기 3회 · 최근 ★★★☆☆ (09-14 16:06) |
| `260917_v1_com2cm_bvt25_30k` | — | 보관 | 2026-09-16_11-17-44_s4_mode1_com2cm_slip15_bvt25_slow075_scratch60k/model_30000.pt | ★★★☆☆ 헤드리스 램프 0→2 m/s 60 s: 낙상 0 · crit 초과 0 · 기울기 max 15.0° | 실기 2회 · 최근 09-18 13:31 · 평가 전 |
| `260917_v2_com2cm_bvt25_60k` | — | 보관 | 2026-09-16_11-17-44_s4_mode1_com2cm_slip15_bvt25_slow075_scratch60k/model_59999.pt | ★★★★☆ 헤드리스 램프 0→2 m/s: 세 후보 중 가장 매끈 — 기울기 구간별 ≤6.6°(max 11.2 | 실기 1회 · 최근 09-18 13:35 · 평가 전 |
| `260917_v3_com2cm_bvt25_57k5` | — | 보관 | 2026-09-16_11-17-44_s4_mode1_com2cm_slip15_bvt25_slow075_scratch60k/model_57500.pt | ★★★☆☆ 헤드리스 램프 0→2 m/s: 낙상 0 · 기울기 max 14.9°(2 m/s) · crit 1샘 | 실기 1회 · 최근 09-18 13:37 · 평가 전 |
| `260922_dev_v5_m45` | — | 활성 | none | — | 금지 (개발용) |
| `260922_v1_m1gen_v2_torso_30k` | — | 보관 | 2026-09-20_23-05-48_s4_mode1_m1gen_v2_torso_nocom_scratch60k/model_30000.pt | ★★★☆☆ 헤드리스 램프(0.5→1.0→1.5→2.0 m/s 계단·정지 반복·회전 0.8) 59 s: 낙상  | 실기 2회 · 최근 ★☆☆☆☆ (09-29 14:07) |
| `260922_v2_m1gen_v2_toeclr_rollonly_26k5` | — | 보관 | 2026-09-22_18-28-05_s4_mode1_m1gen_v2_toeclr_rollonly_scratch60k/model_26500.pt | ★★★★☆ 헤드리스 램프(0.5→1.0→1.5→2.0 m/s 계단·정지 반복·회전 0.8) 59 s, 같은  | 실기 1회 · 최근 ★★★☆☆ (09-29 14:09) |
| `260922_v3_splayband_60k` | — | 보관 | 2026-09-23_15-10-34_s4_mode1_splayband_resume26k_to60k/model_59999.pt | ★★★★☆ 헤드리스 램프(0.5→1.0→1.5→2.0 m/s 계단·정지 반복·회전 0.8) 59 s, 같은  | 실기 3회 · 최근 09-29 14:54 · 평가 전 |
| `260922_v4_mode5_graphC_90k` | — | 보관 | none | ★★★★☆ 메시 장면 mode5 고리 7/7 도착(0.47~3.50 s)·안전 이벤트 0·|qd| 초과는 최 | 실기 2회 · 최근 ★★★★☆ (09-29 15:17) |
| `261001_v1_cmdresample_zhold_87k5` | — | 보관 | 2026-09-30_15-14-59_s4_mode1_cmdresample_zhold_sp2_resume60k_to90k/model_87500.pt | ★★★★☆ 헤드리스 램프(0.5→1.0→1.5→2.0 m/s 계단·정지 반복·회전 0.8) 59 s. C++ | 실기 1회 · 최근 ★★☆☆☆ (10-07 14:51) |
| `261001_v2_cmdresample_zhold_noslip2_sc30k` | — | 보관 | 2026-10-01_19-05-20_s4_mode1_cmdresample_zhold_noslip2_scratch30k/model_29999.pt | ★★★★☆ 헤드리스 램프(v1 과 같은 대본 ramp_cmd.csv 59 s: 0.5→1.0→1.5→2.0  | 실기 1회 · 최근 ★★★☆☆ (10-07 15:02) |
| `261001_v3_yawlock_56k5` | — | 보관 | 2026-10-03_12-14-02_s4_mode1_yawlock2p0_resume30k_to60k/model_56500.pt | ★★★★☆ 헤드리스 램프(v1·v2 와 같은 대본 ramp_cmd.csv 59 s). 낙상 0 · pos_c | 실기 1회 · 최근 ★☆☆☆☆ (10-07 15:16) |
| `261001_v4_baseh765_std05_30k` | — | 보관 | 2026-10-06_15-44-34_s4_mode1_baseh765_std05_resume15k_to30k/model_29999.pt | ★★★★☆ 헤드리스 램프(v1~v3 와 같은 대본 ramp_cmd.csv 59 s, 밴드 해제 확인 발목 | | 실기 1회 · 최근 10-07 15:18 · 평가 전 |
| `261009_v1_schedobs_stepw12_27k5` | — | 보관 | 2026-10-08_13-10-04_s4_mode1_schedobs_stepw12_tiltoff_scratch30k/model_27500.pt | ★★★★☆ 헤드리스 램프(10-07 과 같은 대본 ramp_cmd.csv 59 s: 0.5→1.0→1.5→2 | ★★★★☆ 멈춘 뒤 쏠림이 줄었음. (수동 기록 · 회수 데이터 없음,  |
| `261009_v2_schedobs_stepw12_50k` | — | 보관 | 2026-10-09_15-23-18_s4_mode1_schedobs_stepw12_tiltoff_resume30k_to60k/model_50000.pt | ★★★★☆ 헤드리스 램프(v1 과 같은 대본 ramp_cmd.csv 59 s: 0.5→1.0→1.5→2.0  | ★★★☆☆ 뒤 쏠림이 조금 생김 (수동 기록 · 회수 데이터 없음, 20 |
| `261009_v3_schedobs_stepw12_55k` | — | 보관 | 2026-10-09_15-23-18_s4_mode1_schedobs_stepw12_tiltoff_resume30k_to60k/model_55000.pt | ★★★★☆ 헤드리스 램프(v2 와 같은 대본·같은 세션, 밴드 풀림 확인 발목 |tau| 5.76 Nm, 바 | ★★★☆☆ 조금 뒤쏠림 덜한거 같긴한데.... (수동 기록 · 회수 데이 |
| `261009_v4_standlock_55k` | — | 보관 | 2026-10-11_03-43-19_s4_mode1_standlock_resume50k_to80k/model_55000.pt | ★★★★☆ 헤드리스 램프(v1~v3 과 같은 대본 ramp_cmd.csv 59 s), 밴드 풀림 확인(발목  | ★★☆☆☆ 여기서 부턴 안좋음. 팔을 휘저음. 오히려 좀 어색함. (수동 |
| `261009_v5_standfloor_67k5` | — | 보관 | 2026-10-12_00-25-25_s4_mode1_standfloor_resume55k_to75k/model_67500.pt | ★★★☆☆ 헤드리스 램프(v1~v4 와 같은 대본 ramp_cmd.csv 59 s), 밴드 풀림 확인(발목  | ★★☆☆☆ 여기도 안좋음. 팔을 휘저음. 오히려 좀 어색함. (수동 기록 |
| `261009_v6_armpose_79k5` | — | 보관 | 2026-10-12_21-56-44_s4_mode1_armpose_resume65k_to80k/keep_cand_79500.pt | ★★★★☆ 헤드리스 램프 59 s + 걷다 멈춤 22 s (밴드 해제 확인, 대조군 v4 같은 세션): 낙상 | ★★☆☆☆ suck (수동 기록 · 회수 데이터 없음, 2026-10-2 |
| `261009_v7_f6_s1456_109k` | — | 활성 | 2026-10-27_18-37-42_s4_mode1_m3all250k_resume89k_to109k/keep_108998.pt | ★★★★☆ com1 헤드리스(밴드 해제 확인, 바이너리 = final_v6_deploy 단계 C). ① 사용 | ★★★★☆ 전반적으로 괜찮음. (수동 기록 · 회수 데이터 없음, 202 |
| `261031_v1_pelvisfloor0_arate0p15_32k` | — | 보관 | 2026-10-31_01-49-37_s4_mode1_comfloor5_pelvisfloor0_arate0p15_resume30k_to35k/keep_cand_32000.pt | ★★★★☆ 11-05 재확인 — 별칭 v3(ACTIVE day 261103 에 다시 붙임), 바이너리 = c | ★★☆☆☆ 멈춘뒤 뒤쏠림이 오히려 심해짐. (수동 기록 · 회수 데이터  |
| `261103_v1_i5_groundvar_90k` | — | 보관 | none | ★★★★☆ com1 헤드리스(sim2sim_headless.py, 밴드 해제 확인 발목 |tau| 4.68  | ★★★★★ 누운상태에서 잘 일어나짐. 지금까지 퀄리티는 제일 좋은듯. ( |
| `261103_v2_i5_groundvar2x_106k` | — | 보관 | none | ★★★★☆ com1 헤드리스(sim2sim_headless.py, 밴드 해제 확인 발목 |tau| 4.97  | ★☆☆☆☆ 아예 안일어나짐 왜이럴까? (수동 기록 · 회수 데이터 없음, |
| `261109_v1_groundvar_32k5` | v4 | 활성 | 2026-11-06_20-45-59_s4_mode1_v1rew_groundvar_resume27k5_to35k/keep_32500.pt | ★★★★☆ 11-09 com1 헤드리스(sim2sim_headless.py, 밴드 해제 확인 발목 |tau| | 미실행 |
| `261114_v1_crouch_roll06_60k` | v3 | 활성 | none | ★★★☆☆ 11-14 com1 헤드리스(sim2sim_headless.py), 바이너리 = com1 buil | 미실행 |
| `261121_v1_cup_efppo_98k5` | v2 | 활성 | 2026-11-20_11-11-00_m1e_efppo_d10_k47_h08_rmask2_resume93k5_5k/model_98497.pt | 미실행 — 사용자가 확인 | 미실행 |
| `261122_v1_cup5_efppo_77k` | v1 | 활성 | none | 미실행 — 사용자가 확인 | 미실행 |
| `261128_v5_cup5_efppo_rep2_68k` | v5 | 활성 | none | 미실행 — 사용자가 확인 | 미실행 |
| `261130_v6_cup5_flatbank_rt_80k5` | v6 | 활성 | none | 미실행 — 사용자가 확인 | 미실행 |
| `gmt_multihead_cop_slip` | — | 보관 | (불명) | — | — |
| `gmt_multihead_cwc` | — | 보관 | (불명) | — | — |
| `gmt_multihead_cwc_scratch` | — | 보관 | 2026-07-13_17-31-46_mode1_fh2p0_mirror0p5_v5/model_20000.pt | onnxruntime vs torch max|Δ| = 4.351e-06 (tol 1e-4). mask sli | — |
| `gmt_multihead_v0` | — | 활성 | (불명) | ★★★★☆ 7월 14일에 했었던 policy인데 아주 잘 뜀. 걷기도 하고... 왜 이럴까? base 문제인 | 실기 2회 · 최근 09-14 16:15 · 평가 전 |
| `masked_footz_v0` | — | 보관 | (불명) | — | — |
| `masked_v2_anchormask_modeterm` | — | 보관 | (불명) | — | — |
| `v2_mode3_steps6` | — | 보관 | none | — | — |
| `v3_multihead_s30k_steps6` | — | 보관 | 2026-08-21_16-29-26_s4_mode1_k0p85_symgen_resume15k_to30k/model_29999.pt | — | — |
| `v3_multihead_steps6` | — | 보관 | 2026-08-20_16-12-34_s4_mode1_torsotilt_k0p85_resume50k/model_52000.pt | — | — |
| `v4_multihead_m1colmov2_steps6` | — | 보관 | 2026-08-25_23-30-38_s4_mode1_cad1p15_slowcmd_scratch30k/model_18000.pt | — | 2026-08-26 15:48–15:49 실기 실행 — mode1 · 체 |

## 왜 갈라 두나

슬롯 하나가 60 MB 다. git 은 히스토리에서 그걸 **영원히 안 지운다** — 워킹트리에서
지워도 새로 clone 하는 쪽은 전부 받는다. 그래서 «무게» 만 git 밖으로 내보내고
«정체» 는 git 에 남긴다. 실험이 무엇이었는지는 슬롯을 치워도 사라지지 않는다.

