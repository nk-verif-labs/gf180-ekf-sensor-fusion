# gf180-ekf-sensor-fusion

A **6-DOF Fixed-Point Extended Kalman Filter (EKF) Sensor Fusion Coprocessor** (`ekf_6dof_top`) in Verilog-2001, verified with a bit-exact Python golden model in **Cocotb** (Icarus Verilog & Verilator) and hardened on **GF180MCU 180 nm** (`gf180mcu_fd_sc_mcu7t5v0`) via LibreLane at `40 MHz` (`25.0 ns`).

    make -C tb SIM=icarus
    make -C tb SIM=verilator
