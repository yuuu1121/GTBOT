#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""카메라 프레임 시각의 직선 피팅 (노출 시각표의 핵심). stellarhd_cam camera_node 와 sched_from_topic 이 같이 쓴다."""

import threading

import numpy as np
from builtin_interfaces.msg import Time as TimeMsg


def float_to_stamp(t):
    sec = int(t)
    return TimeMsg(sec=sec, nanosec=int((t - sec) * 1e9))


class ExposureFit:
    """프레임 (번호 k, 시각 t) 의 직선 피팅 t = t0 + k*T. 드롭된 프레임은 번호를 건너뛰어 위상을 지킨다."""

    def __init__(self, window, min_count, max_residual_ms, nominal_period):
        self.window = int(window)
        self.min_count = int(min_count)
        self.max_residual = max_residual_ms / 1000.0
        self.nominal = nominal_period
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        self.ks = []
        self.ts = []
        self.k = -1
        self.last_t = None
        self.t0 = 0.0
        self.period = self.nominal
        self.residual = 0.0
        self.valid = False
        self.drops = 0

    def add(self, t):
        """새 프레임 시각 t 를 넣고 (frame_index, 피팅 노출시각, dropped) 를 돌려준다."""
        with self.lock:
            dropped = 0
            if self.last_t is None:
                self.k = 0
            else:
                # 피팅이 서기 전엔 실제 주기를 모르므로(설정 30fps 여도 15fps 일 수 있음) 드롭 판정 안 함
                n = int(round((t - self.last_t) / self.period)) if self.valid else 1
                if n < 1:
                    n = 1
                dropped = n - 1
                self.drops += dropped
                self.k += n
            self.last_t = t
            self.ks.append(self.k)
            self.ts.append(t)
            if len(self.ks) > self.window:
                del self.ks[0]
                del self.ts[0]
            self._fit()
            fitted = self.t0 + self.k * self.period if self.valid else t
            return self.k, fitted, dropped

    def _fit(self):
        n = len(self.ks)
        if n < self.min_count:
            self.valid = False
            return
        k = np.asarray(self.ks, dtype=np.float64)
        t = np.asarray(self.ts, dtype=np.float64)
        k0, tb = k[0], t[0]
        kk, tt = k - k0, t - tb
        slope, icpt = np.polyfit(kk, tt, 1)
        res = tt - (slope * kk + icpt)
        self.residual = float(res.std())
        ref = self.period if self.valid else self.nominal
        if self.residual > self.max_residual or not (0.5 * ref < slope < 2.0 * ref) or slope <= 0:
            # 타임스탬프가 튀었음 (USB 끊김 등). 표본을 버리고 처음부터 다시 모은다
            self.valid = False
            self.ks = self.ks[-1:]
            self.ts = self.ts[-1:]
            return
        self.period = float(slope)
        self.t0 = float(tb + icpt - slope * k0)
        self.valid = True

    def snapshot(self):
        with self.lock:
            return dict(k=self.k, t0=self.t0, period=self.period, residual=self.residual,
                        count=len(self.ks), valid=self.valid, drops=self.drops)
