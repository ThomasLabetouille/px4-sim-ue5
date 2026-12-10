#!/usr/bin/env python3
"""Mutation check for SimCore, NavEst and Interop: each mutant is a deliberate bug that the unit tests MUST catch.

Copies the repository to a temporary directory, applies one mutation at a time, rebuilds and runs
the unit tests of the module it touches. A mutant that survives (tests still pass) means a test that cannot fail: the script
exits with status 1. Usage: python3 Tools/mutation_check.py [--build-dir DIR]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# (file, original text, mutated text, what the mutant breaks)
MUTANTS = [
    ("SimCore/src/rigid_body.cpp", "w.moment_b - s.omega_b.cross(Jw)", "w.moment_b + s.omega_b.cross(Jw)",
     "gyroscopic term of Euler's equation"),
    ("SimCore/src/rigid_body.cpp", "k2.vel_dot * 2.0 + k3.vel_dot * 2.0", "k2.vel_dot + k3.vel_dot * 2.0",
     "RK4 weights"),
    ("SimCore/src/quadrotor.cpp", "r.direction * p_.moment_constant * thrust", "-r.direction * p_.moment_constant * thrust",
     "rotor drag torque sign (yaw)"),
    ("SimCore/src/fixed_wing.cpp", "cmd_.elevator = -clamp", "cmd_.elevator = clamp",
     "elevator sign PX4 -> book convention"),
    ("SimCore/src/fixed_wing.cpp", "a_.C_m_q * cq * q", "a_.C_m_q * cq * 0.0",
     "pitch damping"),
    ("SimCore/src/fixed_wing.cpp", "a_.C_ell_r * bp * r", "a_.C_ell_r * bp * r * 0.5",
     "roll due to yaw rate halved (spiral, SIM-FW-005)"),
    ("SimCore/src/simulator.cpp", "sc.imu.gyro_noise_density / std::sqrt(dt)", "sc.imu.gyro_noise_density * std::sqrt(dt)",
     "noise density to per-sample sigma"),
    ("SimCore/src/simulator.cpp", "gnss_queue_.front().time_us + latency_us <= t_us_", "gnss_queue_.front().time_us <= t_us_",
     "GNSS latency"),
    ("SimCore/src/frames.cpp", "-cl * co, -cl * so, -sl", "cl * co, cl * so, sl",
     "ECEF to NED rotation (down axis)"),
    # NavEst (onboard estimator)
    ("NavEst/src/eskf.cpp", "if (cfg_.gnss_bias_tau > 0.0) H.block<3, 3>(0, IGB).setIdentity();", "",
     "GNSS bias missing from the GNSS measurement model"),
    ("NavEst/src/eskf.cpp", "qd[IGB + k] = sg * sg * (1.0 - phi_g * phi_g);", "qd[IGB + k] = 0.0;",
     "GNSS bias process noise"),
    ("NavEst/src/nav_runner.cpp", "if (f.time_us > delay_us) process(f.time_us - delay_us);", "process(f.time_us);",
     "delayed fusion horizon"),
    ("NavEst/src/nav_runner.cpp", "        e.predict(s.dth, s.dv, s.dt);\n        t = s.t;", "        t = s.t;",
     "output predictor"),
    # Interop (DIS output)
    ("Interop/src/dis.cpp", "e.theta = -std::asin", "e.theta = std::asin",
     "DIS pitch angle sign"),
    ("Interop/src/dis.cpp", "s.q_nb.toMatrix().transpose() * r_ne", "s.q_nb.toMatrix().transpose()",
     "DIS orientation relative to NED instead of ECEF"),
    ("Interop/src/dis.cpp", "u8(static_cast<uint8_t>(v >> 8)); u8(static_cast<uint8_t>(v));",
     "u8(static_cast<uint8_t>(v)); u8(static_cast<uint8_t>(v >> 8));", "DIS byte order (16-bit fields)"),
    ("Interop/src/dis.cpp", "return static_cast<uint32_t>(u << 1);", "return static_cast<uint32_t>(u);",
     "DIS timestamp not shifted"),
]
TESTS = {"SimCore": [["SimCore", "simcore_tests"]],
         "NavEst": [["NavEst", "navest_tests"], ["NavEst", "navest_alloc_test"]],
         "Interop": [["Interop", "interop_tests"]]}


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep", action="store_true", help="keep the temporary directory")
    args = ap.parse_args()
    tmp = tempfile.mkdtemp(prefix="simcore_mut_")
    src = os.path.join(tmp, "src")
    shutil.copytree(ROOT, src, ignore=shutil.ignore_patterns(".git", "build*", "Unreal", "logs"))
    build = os.path.join(tmp, "build")
    r = run(["cmake", "-S", src, "-B", build, "-G", "Ninja", "-DPX4SIM_BUILD_PX4LINK=OFF", "-DPX4SIM_WERROR=OFF"], tmp)
    if r.returncode != 0:
        print(r.stdout)
        return 2
    # The unmutated code must pass every test first: a test that already fails would "kill" any mutant.
    b = run(["cmake", "--build", build], tmp)
    if b.returncode != 0:
        print(b.stdout)
        return 2
    for exe in [e for group in TESTS.values() for e in group]:
        if run([os.path.join(build, *exe)], tmp).returncode != 0:
            print(f"[ERROR] {'/'.join(exe)} fails on the unmutated code")
            return 2
    survivors = 0
    for path, before, after, what in MUTANTS:
        f = os.path.join(src, path)
        text = open(f).read()
        if text.count(before) != 1:
            print(f"[ERROR] mutant '{what}': pattern not found exactly once in {path}")
            survivors += 1
            continue
        open(f, "w").write(text.replace(before, after))
        b = run(["cmake", "--build", build], tmp)
        if b.returncode != 0:
            verdict = "KILLED (does not compile)"
        else:
            failed = any(run([os.path.join(build, *exe)], tmp).returncode != 0 for exe in TESTS[path.split("/")[0]])
            verdict = "KILLED" if failed else "SURVIVED"
        open(f, "w").write(text)
        if verdict == "SURVIVED":
            survivors += 1
        print(f"[{verdict:8}] {what}  ({path})")
    if not args.keep:
        shutil.rmtree(tmp)
    print(f"{len(MUTANTS) - survivors}/{len(MUTANTS)} mutants killed")
    return 1 if survivors else 0


if __name__ == "__main__":
    sys.exit(main())
