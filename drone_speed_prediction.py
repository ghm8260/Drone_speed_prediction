"""
모터/프로펠러/기체 중량 데이터로 최대 비행 속도를 예측하는 2가지 방법.

1) method1_theoretical_max_speed
   전진비(advance ratio) 이론에 기반한 "무추력(zero-thrust) 이론적 상한" 계산.
   Ct(J) = Ct0 * (1 - J/J0), J0 ≈ P/D 인 이상적(무슬립) 조건에서
   V0 = n * P ("피치 스피드") 에서 추력이 정확히 0이 된다.

2) method2_equilibrium_speed
   정지추력으로부터 Ct0를 역산한 뒤, 가용추력(T_avail)과 필요추력(T_req, 중량+항력의
   벡터합)이 평형을 이루는 실제 속도를 수치적으로(이분법) 구한다.
"""

import json
import math
import os
import sys

G = 9.81  # m/s^2
RHO_DEFAULT = 1.225  # kg/m^3, 표준 대기 밀도
IN_TO_M = 0.0254
DEFAULT_CONFIG_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.json")


def load_config(path=None):
    """config.json(또는 지정된 경로)에서 기체 스펙 파라미터를 읽어온다.

    프로펠러 직경/피치는 inch(prop_diameter_in, prop_pitch_in)로 입력받아
    이후 계산에 쓰이는 m 단위(prop_diameter_m, prop_pitch_m)로 자동 환산한다.
    """
    path = path or DEFAULT_CONFIG_PATH
    if not os.path.isfile(path):
        raise FileNotFoundError(
            f"설정 파일을 찾을 수 없습니다: {path}\n"
            "README.md의 config.json 예시를 참고해 파일을 생성하세요."
        )
    with open(path, "r", encoding="utf-8") as f:
        config = json.load(f)

    config["prop_diameter_m"] = config["prop_diameter_in"] * IN_TO_M
    config["prop_pitch_m"] = config["prop_pitch_in"] * IN_TO_M
    return config


def method1_theoretical_max_speed(rpm, pitch_m):
    """전진비 이론 기반 무추력 이론적 상한 속도 (피치 스피드, V0)."""
    n = rpm / 60  # rev/s
    v0_ms = n * pitch_m
    v0_kmh = v0_ms * 3.6
    return {"n_rps": n, "V0_ms": v0_ms, "V0_kmh": v0_kmh}


def method2_equilibrium_speed(
    rpm,
    prop_diameter_m,
    prop_pitch_m,
    static_thrust_per_motor_g,
    num_motors,
    weight_kg,
    CdA_m2,
    rho=RHO_DEFAULT,
    tol=1e-6,
    max_iter=100,
):
    """추력-항력 평형식을 풀어 실제 도달 가능한 속도를 구한다."""
    m1 = method1_theoretical_max_speed(rpm, prop_pitch_m)
    n, v0 = m1["n_rps"], m1["V0_ms"]

    t0_n = static_thrust_per_motor_g * G / 1000  # g -> N
    ct0 = t0_n / (rho * n**2 * prop_diameter_m**4)
    w_n = weight_kg * G

    def t_avail(v):
        return num_motors * t0_n * (1 - v / v0)

    def t_req(v):
        drag = 0.5 * rho * CdA_m2 * v**2
        return math.sqrt(w_n**2 + drag**2)

    def f(v):
        return t_avail(v) - t_req(v)

    lo, hi = 0.0, v0
    if f(lo) < 0:
        # 정지 상태에서도 추력이 중량을 못 이기는 경우 (이 모델 가정상 발생하지 않아야 함)
        raise ValueError("정지추력이 중량을 지지하지 못합니다. 입력값을 확인하세요.")

    for _ in range(max_iter):
        mid = (lo + hi) / 2
        if f(mid) > 0:
            lo = mid
        else:
            hi = mid
        if hi - lo < tol:
            break

    v_ms = (lo + hi) / 2
    return {
        "Ct0": ct0,
        "T0_N": t0_n,
        "W_N": w_n,
        "V0_ms": v0,
        "V_ms": v_ms,
        "V_kmh": v_ms * 3.6,
    }


def sensitivity_sweep(
    rpm,
    prop_diameter_m,
    prop_pitch_m,
    static_thrust_per_motor_g,
    num_motors,
    weight_kg,
    CdA_list,
    rho=RHO_DEFAULT,
):
    """CdA 값을 바꿔가며 method2 결과가 얼마나 민감한지 확인."""
    results = []
    for cda in CdA_list:
        r = method2_equilibrium_speed(
            rpm,
            prop_diameter_m,
            prop_pitch_m,
            static_thrust_per_motor_g,
            num_motors,
            weight_kg,
            cda,
            rho=rho,
        )
        results.append((cda, r["V_ms"], r["V_kmh"]))
    return results


if __name__ == "__main__":
    config_path = sys.argv[1] if len(sys.argv) > 1 else None
    config = load_config(config_path)

    rpm = config["rpm"]
    prop_diameter_m = config["prop_diameter_m"]
    prop_pitch_m = config["prop_pitch_m"]
    static_thrust_per_motor_g = config["static_thrust_per_motor_g"]
    num_motors = config["num_motors"]
    weight_kg = config["weight_kg"]
    CdA_m2 = config["CdA_m2"]
    cda_list = config.get("cda_sensitivity_list", [0.015, 0.02, 0.025, 0.03, 0.04])

    print("=" * 60)
    print("방법 1: 전진비(advance ratio) 이론 기반 이론적 상한")
    print("=" * 60)
    m1 = method1_theoretical_max_speed(rpm, prop_pitch_m)
    print(f"n (회전수)        = {m1['n_rps']:.1f} rev/s")
    print(f"V0 (피치 스피드)  = {m1['V0_ms']:.1f} m/s = {m1['V0_kmh']:.1f} km/h")
    print("  -> 추력이 정확히 0이 되는 이론적 상한 (슬립 0%)")

    print()
    print("=" * 60)
    print("방법 2: 추력-항력 평형식 기반 실제 도달 속도")
    print("=" * 60)
    m2 = method2_equilibrium_speed(
        rpm,
        prop_diameter_m,
        prop_pitch_m,
        static_thrust_per_motor_g,
        num_motors,
        weight_kg,
        CdA_m2,
    )
    print(f"Ct0 (역산된 추력계수) = {m2['Ct0']:.4f}")
    print(f"T0 (모터당 정지추력)  = {m2['T0_N']:.1f} N")
    print(f"W (기체 중량)         = {m2['W_N']:.1f} N")
    print(f"V (평형 속도)         = {m2['V_ms']:.1f} m/s = {m2['V_kmh']:.1f} km/h")
    ratio = m2["V_ms"] / m2["V0_ms"] * 100
    print(f"  -> 이론적 상한 대비 {ratio:.0f}%")

    print()
    print("=" * 60)
    print("CdA 민감도 분석 (방법 2)")
    print("=" * 60)
    for cda, v_ms, v_kmh in sensitivity_sweep(
        rpm,
        prop_diameter_m,
        prop_pitch_m,
        static_thrust_per_motor_g,
        num_motors,
        weight_kg,
        cda_list,
    ):
        print(f"CdA = {cda:.3f} m^2  ->  V = {v_ms:.1f} m/s = {v_kmh:.1f} km/h")
