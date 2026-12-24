from realworld.localization.imu_correction_gate import CorrectionGate


def test_delayed_odometry_waits_for_imu_history():
    gate = CorrectionGate()
    for t in (10.0, 10.1, 10.2):
        gate.add_imu(t, now=t)
    assert not gate.accept(9.8, now=10.2)
    assert gate.accept(10.1, now=10.2)
    assert not gate.accept(10.1, now=10.2)
    assert not gate.accept(10.11, now=10.2)  # no IMU after previous correction
    gate.add_imu(10.3, now=10.3)
    assert gate.accept(10.25, now=10.3)
    assert not gate.accept(10.26, now=11.)  # IMU stream is stale


def test_clock_jump_latches_fault():
    gate = CorrectionGate()
    gate.add_imu(10., 10.)
    gate.add_imu(10.1, 10.1)
    assert gate.accept(10.05, 10.1)
    gate.add_imu(5., 10.2)
    gate.add_imu(5.1, 10.3)
    assert not gate.accept(5.05, 10.3)
