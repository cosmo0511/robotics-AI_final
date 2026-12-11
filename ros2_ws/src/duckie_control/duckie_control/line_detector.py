"""카메라 영상 -> 검은 라인 중심 · 빨간 정지선 검출 (OpenCV, ROS 비의존).

방법 (과제 안내서 그림 6 방식을 바탕으로 구현):
  1) BGR -> HSV 변환
  2) 검은색 마스크: V(밝기) <= black_v_max  (빨간 픽셀은 제외)
     빨간색 마스크: (H <= red_h_low  또는  H >= red_h_high) 이고 S >= red_s_min, V >= red_v_min
     (OpenCV Hue 0~179 에서 빨강은 0 근처와 179 근처 두 범위)
  3) 관심 영역(ROI) = 영상 아래쪽 일부. 모폴로지 열림으로 잡음 제거
  4) 검은 마스크에서 가장 큰 연결 성분 -> 무게중심 cx, 오차 e = (cx - W/2) / (W/2)  (-1 ~ +1, 오른쪽 +)
  5) 빨간 마스크 픽셀 수와 평균 행(row) -> 정지선 거리 판단
"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class DetectorParams:
    roi_top: float = 0.55          # 검은 라인 ROI 시작 (영상 높이 비율). 0.55 -> 아래 45 %
    red_roi_top: float = 0.30      # 정지선 ROI 시작 (조금 더 멀리 봐서 미리 감속)
    black_v_max: int = 120         # 검은색 판정 밝기 상한 (0~255). Isaac 렌더링 라인 V≈73
    black_s_max: int = 255         # 검은색 판정 채도 상한 (기본: 사용 안 함)
    red_h_low: int = 10            # 빨강 Hue 범위 1: 0 ~ red_h_low
    red_h_high: int = 170          # 빨강 Hue 범위 2: red_h_high ~ 179
    red_s_min: int = 100
    red_v_min: int = 70
    min_line_area: int = 120       # 라인으로 인정할 최소 픽셀 수 (ROI 안)
    min_red_area: int = 150        # 정지선으로 인정할 최소 픽셀 수
    morph_kernel: int = 3          # 열림 연산 커널 크기 (0 = 사용 안 함)


@dataclass
class Detection:
    line_found: bool
    error: float                   # 정규화 횡오차 e (-1 ~ +1, 라인이 화면 오른쪽이면 +)
    cx: float                      # 라인 무게중심 x [px]
    cy: float                      # 라인 무게중심 y [px]
    line_area: int
    red_found: bool
    red_row: float                 # 정지선 픽셀 평균 행 [px] (없으면 -1)
    red_area: int
    black_mask: np.ndarray | None = None
    red_mask: np.ndarray | None = None


class LineDetector:
    def __init__(self, params: DetectorParams | None = None):
        self.p = params or DetectorParams()

    def masks(self, bgr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p = self.p
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
        red = (((h <= p.red_h_low) | (h >= p.red_h_high)) & (s >= p.red_s_min) & (v >= p.red_v_min))
        black = (v <= p.black_v_max) & (s <= p.black_s_max) & ~red
        black = black.astype(np.uint8) * 255
        red = red.astype(np.uint8) * 255
        if p.morph_kernel > 0:
            k = np.ones((p.morph_kernel, p.morph_kernel), np.uint8)
            black = cv2.morphologyEx(black, cv2.MORPH_OPEN, k)
            red = cv2.morphologyEx(red, cv2.MORPH_OPEN, k)
        return black, red

    def detect(self, bgr: np.ndarray, keep_masks: bool = False) -> Detection:
        p = self.p
        H, W = bgr.shape[:2]
        black, red = self.masks(bgr)
        y0 = int(H * p.roi_top)
        yr0 = int(H * p.red_roi_top)

        # --- 검은 라인: ROI 안 가장 큰 연결 성분 ---
        roi = black[y0:, :]
        n, labels, stats, cents = cv2.connectedComponentsWithStats(roi, connectivity=8)
        line_found, err, cx, cy, area = False, 0.0, -1.0, -1.0, 0
        if n > 1:
            i = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area >= p.min_line_area:
                line_found = True
                cx, cy = float(cents[i][0]), float(cents[i][1]) + y0
                err = (cx - W / 2.0) / (W / 2.0)

        # --- 빨간 정지선 ---
        rroi = red[yr0:, :]
        ys, _ = np.nonzero(rroi)
        red_area = int(ys.size)
        red_found = red_area >= p.min_red_area
        red_row = float(ys.mean()) + yr0 if red_found else -1.0

        return Detection(
            line_found=line_found, error=float(err), cx=cx, cy=cy, line_area=area,
            red_found=red_found, red_row=red_row, red_area=red_area,
            black_mask=black if keep_masks else None, red_mask=red if keep_masks else None,
        )


def draw_debug(bgr: np.ndarray, det: Detection, p: DetectorParams, state: str, v: float, w: float,
               stop_row: float) -> np.ndarray:
    """디버그 영상: 마스크 색칠, ROI, 라인 중심, 정지 기준 행, 상태·명령 표시."""
    out = bgr.copy()
    H, W = out.shape[:2]
    if det.black_mask is not None:
        out[det.black_mask > 0] = (0.5 * out[det.black_mask > 0] + np.array([0, 127, 0])).astype(np.uint8)
    if det.red_mask is not None:
        out[det.red_mask > 0] = (0.5 * out[det.red_mask > 0] + np.array([127, 0, 127])).astype(np.uint8)
    y0, yr0 = int(H * p.roi_top), int(H * p.red_roi_top)
    cv2.rectangle(out, (0, y0), (W - 1, H - 1), (255, 128, 0), 1)
    cv2.line(out, (0, yr0), (W - 1, yr0), (255, 0, 255), 1)
    cv2.line(out, (0, int(stop_row)), (W - 1, int(stop_row)), (0, 0, 255), 1)
    cv2.line(out, (W // 2, y0), (W // 2, H - 1), (200, 200, 200), 1)
    if det.line_found:
        cv2.circle(out, (int(det.cx), int(det.cy)), 5, (255, 255, 255), -1)
        cv2.arrowedLine(out, (W // 2, int(det.cy)), (int(det.cx), int(det.cy)), (0, 255, 255), 2)
    if det.red_found:
        cv2.circle(out, (W // 2, int(det.red_row)), 4, (0, 0, 255), -1)
    txt = f"{state} e={det.error:+.2f} v={v:.3f} w={w:+.2f}"
    cv2.putText(out, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 3)
    cv2.putText(out, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
    return out
