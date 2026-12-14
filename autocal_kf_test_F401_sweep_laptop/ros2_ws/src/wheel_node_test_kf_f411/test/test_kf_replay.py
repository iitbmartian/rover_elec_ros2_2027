"""The Python replay and frame decoding against the firmware's own C functions."""
import ctypes
import pathlib
import shutil
import struct
import subprocess
import types

import numpy as np
import pytest

from wheel_node_test_kf_f411 import kf_replay as kf

SRC = pathlib.Path(__file__).resolve().parents[4] / 'stm32_fl_kf_test_kf_F401/Core/Src/mobility_peripherals.c'

HARNESS = r'''
#include <stdint.h>
#include <stdbool.h>
#define EKF_COUNTS_PER_REV 4096.0f
#define EKF_QUAD_COUNTS_PER_REV 16128.0f
#define EKF_T_MOTOR 0.15f
#define EKF_PREDICT_DT_MAX_S 0.05f
#define EKF_QUAD_STALL_TIMEOUT_MS 3000
static uint32_t ms;
#define HAL_GetTick() ms
static float ekf_theta, ekf_omega, ekf_P11 = 0.01f, ekf_P12, ekf_P22 = 0.01f;
static float ekf_q_theta, ekf_q_omega, ekf_r_mag, ekf_r_gyro, ekf_r_quad;
static uint32_t ekf_mag_zero_offset, ekf_last_predict_tick, quad_stall_since_tick;
static int32_t ekf_quad_zero_offset;
static uint16_t quad_stall_last_raw;
static bool ekf_mag_trust = true, ekf_gyro_trust = true, ekf_quad_fusion_enabled = true;
static bool quad_stall_seen_first, ekf_quad_stalled;
static float ekf_wrap(float a){ while (a >= 4096.0f) a -= 4096.0f; while (a < 0.0f) a += 4096.0f; return a; }
static float ekf_wrap_diff(float a, float b){ float d = a - b; while (d > 2048.0f) d -= 4096.0f;
	while (d < -2048.0f) d += 4096.0f; return d; }
static float cal_current_bias(float raw){ (void)raw; return 0.0f; }
/*FUNCTIONS*/
void start(float theta, const float *p){ ekf_theta = theta; ekf_omega = 0; ekf_P11 = 0.01f; ekf_P12 = 0; ekf_P22 = 0.01f;
	ms = 0; ekf_last_predict_tick = 0; quad_stall_seen_first = false;
	ekf_q_theta = p[0]; ekf_q_omega = p[1]; ekf_r_mag = p[2]; ekf_r_gyro = p[3]; ekf_r_quad = p[4]; }
/* one 10 ms sensor round: a main-loop pass per ms (predict + quad), then mag and gyro */
float round_10ms(uint16_t mag, uint16_t quad0, uint16_t quad1, float gyro){
	for (int k = 1; k <= 10; k++){ ms++; ekf_predict();
		ekf_update_quad((uint16_t)(quad0 + (int)((quad1 - quad0) * k / 10))); }
	ekf_update_mag(mag); ekf_update_gyro(gyro); return ekf_theta; }
'''


def function(source, signature):
    start = source.index(signature)
    return source[start:source.index('\n}', start) + 3]


def test_replay_matches_the_firmware_filter(tmp_path):
    if shutil.which('gcc') is None or not SRC.exists():
        pytest.skip('needs gcc and the firmware source next to ros2_ws')
    source = SRC.read_text()
    code = '\n'.join(function(source, s) for s in (
        'void ekf_predict(void){', 'void ekf_update_mag(uint16_t', 'void ekf_update_gyro(float',
        'void ekf_update_quad(uint16_t'))
    (tmp_path / 'f.c').write_text(HARNESS.replace('/*FUNCTIONS*/', code))
    subprocess.run(['gcc', '-shared', '-fPIC', '-o', str(tmp_path / 'f.so'), str(tmp_path / 'f.c')], check=True)
    lib = ctypes.CDLL(str(tmp_path / 'f.so'))
    lib.start.argtypes = [ctypes.c_float, ctypes.POINTER(ctypes.c_float)]
    lib.round_10ms.argtypes = [ctypes.c_uint16] * 3 + [ctypes.c_float]
    lib.round_10ms.restype = ctypes.c_float

    n = 600
    t = np.arange(n) * 0.01
    true = 1000.0 + 600.0 * np.sin(1.3 * t)
    mag = np.round(true).astype(int)
    quad = np.round(4000 + (true - true[0]) * 16128 / 4096).astype(int)
    rate = np.gradient(true, t).astype(int)
    rec = {'t': t, 'raw_mag': mag.astype(float), 'raw_quad': quad, 'u': rate.astype(float),
           'flags': np.full(n, kf.FLAG_MAG_OK | kf.FLAG_GYRO_OK), 'loops': np.full(n, 10.0),
           'seq': np.arange(n) % 256}
    rec = kf.measurements(rec)
    rec['z_quad'] = kf.wrap(quad * 4096 / 16128)      # same zero as the C side (offset 0)
    for params in (kf.FINAL_VALUES, dict(kf.NEW_Q, r_mag=2.0, r_gyro=900.0, r_quad=40.0)):
        values = (ctypes.c_float * 5)(*[params[k] for k in kf.PARAM_NAMES])
        lib.start(float(mag[0]), values)
        board = [float(mag[0])] + [lib.round_10ms(int(mag[i]), int(quad[i - 1]), int(quad[i]), float(rate[i]))
                                   for i in range(1, n)]
        ours = kf.replay(rec, [params])['theta'][:, 0]
        err = np.abs(kf.wrap_diff(ours, np.array(board)))
        assert err.max() < 1.5   # counts (0.13 deg)


FRAME_HARNESS = r'''
#include <stdint.h>
#include <stdbool.h>
#define dSTANDARD_CAN_MSG_ID_2_0B 1
typedef struct { struct { int idType, id, dlc; uint8_t data0, data1, data2, data3, data4, data5, data6, data7; } frame; } uCAN_MSG;
static uCAN_MSG tx_raw, sent; static uint16_t raw_data_msg = 7;
static uint8_t angle[2], status_as; static bool as_ok, bno_ok, ekf_quad_stalled;
static float fused_imu_rate_counts_per_s; static uint32_t raw_loop_count, tx_drop_count, tim; static int htim3;
#define __HAL_TIM_GET_COUNTER(x) tim
static int CANSPI_Transmit(uCAN_MSG *m){ sent = *m; return 1; }
/*FUNCTIONS*/
void send(int mag, int quad, int gyro, int st, int ok, int bno, int stalled, int loops, uint8_t *out){
	angle[0] = mag >> 8; angle[1] = mag & 0xFF; tim = quad; fused_imu_rate_counts_per_s = gyro; status_as = st;
	as_ok = ok; bno_ok = bno; ekf_quad_stalled = stalled; raw_loop_count = loops; CAN_Send_RawData();
	uint8_t *d = &sent.frame.data0; for (int i = 0; i < 8; i++) out[i] = d[i]; }
'''


def test_bridge_decodes_the_firmware_raw_frame(tmp_path):
    bridge = pytest.importorskip('wheel_node_test_kf_f411.fused_data_can_bridge')
    if shutil.which('gcc') is None or not SRC.exists():
        pytest.skip('needs gcc and the firmware source next to ros2_ws')
    code = function(SRC.read_text(), 'void CAN_Send_RawData(void){')
    (tmp_path / 'r.c').write_text(FRAME_HARNESS.replace('/*FUNCTIONS*/', code))
    subprocess.run(['gcc', '-shared', '-fPIC', '-o', str(tmp_path / 'r.so'), str(tmp_path / 'r.c')], check=True)
    lib = ctypes.CDLL(str(tmp_path / 'r.so'))
    published = []
    node = types.SimpleNamespace(pub_raw=types.SimpleNamespace(publish=lambda m: published.append(list(m.data))),
                                 _last_theta=321.0)
    out = (ctypes.c_uint8 * 8)()
    lib.send(4095, 16127, -1234, 0x20, 1, 1, 0, 57, out)
    bridge.FusedDataCanBridge._handle_raw_data(node, bytes(out))
    lib.send(1, 0, 900, 0x10, 0, 0, 1, 1600, out)
    bridge.FusedDataCanBridge._handle_raw_data(node, bytes(out))
    mag, quad, gyro, flags, seq, loops, live = published[0]
    assert live == 321.0
    assert (mag, quad, gyro, seq, loops) == (4095, 16127, -1234, 0, 57)
    assert int(flags) == kf.FLAG_MAG_OK | kf.FLAG_GYRO_OK | kf.FLAG_MD
    mag, quad, gyro, flags, seq, loops, live = published[1]
    assert (mag, quad, gyro, seq, loops) == (1, 0, 900, 1, 1600)
    assert int(flags) == kf.FLAG_QUAD_STALLED | kf.FLAG_ML


def test_dead_quad_does_not_hide_the_other_sensors():
    n = 1000
    t = np.arange(n) * 0.01
    mag = kf.wrap(1000 + 500 * np.sin(2 * t))
    rec = {'t': t, 'raw_mag': mag, 'raw_quad': np.zeros(n, int), 'u': np.gradient(kf.unwrap(mag), t)}
    check = kf.motion_check(rec)
    assert check['mag_range_deg'] > 80 and check['quad_range_deg'] == 0
    assert check['gyro_slope'] == pytest.approx(1.0, abs=0.1)
    assert any(p.startswith('quad: does not move') for p in kf.sensor_problems(check))


def test_lost_frames_are_counted_and_do_not_shrink_time():
    rows = [[0.01 * s, 100, 0, 0, 1, s % 256, 10] for s in range(600) if not 100 <= s < 104]
    rec = kf.recording(rows)
    assert kf.stream_stats(rec)['lost_on_can'] == 4
    assert rec['t'][-1] == pytest.approx(5.99)
    # a 2 s network stall delivers consecutive frames late: no time may be added
    late = [[r[0] + (2.0 if i >= 300 else 0.0), *r[1:]] for i, r in enumerate(rows)]
    assert kf.recording(late)['t'][-1] == pytest.approx(5.99)
