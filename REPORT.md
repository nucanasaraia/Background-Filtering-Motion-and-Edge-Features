# FSIV SmartFilter – Technical Report

## Overview

FSIV SmartFilter is a real-time background blur system that uses optical flow for motion detection and Canny edge detection to refine foreground segmentation. The foreground stays sharp while the background is selectively blurred.

---

## Build Instructions

```bash
cd ~/Downloads/p4_chemi
mkdir -p build && cd build
cmake ..
make
```

Executable: `build/fsiv_smartfilter`

---

## Basic Usage

**Webcam:**
```bash
./fsiv_smartfilter --camera=0
```

**Video file:**
```bash
./fsiv_smartfilter --video=input.mp4 --out=output.mp4
```

---

## Parameters

| Parameter | Range | Default | Description |
|-----------|-------|---------|-------------|
| `--alpha` | 0.0-1.0 | 0.8 | Temporal smoothing (higher = smoother) |
| `--tflow` | 0.0-5.0 | 0.6 | Motion threshold (lower = more sensitive) |
| `--blur` | 0-20 | 7 | Background blur radius |
| `--canny_low` | 0-255 | 50 | Edge detection lower threshold |
| `--canny_high` | 0-255 | 150 | Edge detection upper threshold |
| `--edge_dil` | 0-10 | 2 | Edge dilation radius |

---

## Configuration Examples

**Standard configuration:**
```bash
./fsiv_smartfilter --camera=0 --alpha=0.8 --tflow=0.6 --blur=7
```

**High motion sensitivity:**
```bash
./fsiv_smartfilter --camera=0 --tflow=0.3 --alpha=0.75 --blur=12
```

**Indoor/low light:**
```bash
./fsiv_smartfilter --camera=0 --alpha=0.85 --tflow=0.4 --canny_low=40 --canny_high=120
```

**Video processing:**
```bash
./fsiv_smartfilter --video=test.webm --out=output.mp4 --alpha=0.82 --tflow=0.55 --blur=8
```

---

## Interactive Controls

### Windows
- **FSIV Output**: Final result with trackbars for real-time adjustment
- **FSIV Debug**: Shows flow magnitude | edges | mask

### Keyboard
- **ESC** or **Q**: Exit
- **S**: Save 5 diagnostic images (original, blurred, flow, mask, result)

### Trackbars
All parameters adjustable in real-time via trackbars in Output window.

---

## Algorithm

1. **Motion Detection**: Farnebäck optical flow computes pixel displacement between frames
2. **Edge Detection**: Canny identifies structural boundaries
3. **Mask Combination**: Combines motion and edge masks
4. **Temporal Smoothing**: Exponential moving average prevents flickering
5. **Selective Blur**: Gaussian blur applied only to background regions

---

## Parameter Tuning Guide

**Alpha (0.75-0.85 recommended)**
- Higher values = smoother, more stable
- Lower values = faster response, potential flickering

**T_flow (0.5-0.7 recommended)**
- Lower = detects subtle movements
- Higher = requires obvious motion

**Blur (7-10 recommended)**
- Use odd numbers for optimal results
- 3-5: subtle, 7-10: professional, 12+: artistic

**Canny thresholds**
- Standard: low=50, high=150
- Low light: low=40, high=120
- High contrast: low=60, high=180

**Edge dilation (2-4 recommended)**
- Prevents background leakage into foreground

---

## Conclusion

FSIV SmartFilter effectively combines motion analysis and edge detection for real-time background segmentation. The interactive parameter controls make it adaptable to various scenarios.

