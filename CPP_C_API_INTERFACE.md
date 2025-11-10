# C++ ↔ C API Interface Documentation

This document describes the exact interface between Python and C++ for sending hand tracker data to MANUS Core.

## Overview

The system has a **three-layer architecture**:

1. **Python layer** (isaaclab): Calls the C API function
2. **C API layer** (IsaacSimHandTrackerCAPI.so): Forwards to C++ implementation
3. **C++ layer** (IsaacSimManusHandTracking.so): Implements MANUS Core integration

---

## C API Function Signature

### Function Declaration

**Location**: `include/isaac-handtracking-plugin/IsaacSimHandTrackerCAPI.h`

```c
ISAACSIM_HANDTRACKER_API bool IsaacSimHandTracker_SendData(
    const float* left_hand_positions,      // Array of left hand positions
    int left_positions_count,              // Number of floats in left_hand_positions
    const float* left_hand_rotations,      // Array of left hand rotations (quaternions)
    int left_rotations_count,              // Number of floats in left_hand_rotations
    const float* right_hand_positions,     // Array of right hand positions
    int right_positions_count,             // Number of floats in right_hand_positions
    const float* right_hand_rotations,     // Array of right hand rotations (quaternions)
    int right_rotations_count              // Number of floats in right_hand_rotations
);
```

### Return Value

- **`true`**: Data successfully sent to MANUS Core
- **`false`**: Error occurred (see stderr for details)

---

## Data Format Specification

### Position Data

**Format**: Array of 3D coordinates `[x, y, z]` in meters

**Example for 1 left wrist tracker**:
```
left_hand_positions = [0.1, 0.0, 0.5]
left_positions_count = 3
```

**Example for 2 left wrist trackers**:
```
left_hand_positions = [
    0.1, 0.0, 0.5,    // Tracker 0: [x, y, z]
    0.15, 0.05, 0.52  // Tracker 1: [x, y, z]
]
left_positions_count = 6
```

### Rotation Data

**Format**: Array of quaternions `[w, x, y, z]` (scalar-first)

**Example for 1 left wrist tracker (identity rotation)**:
```
left_hand_rotations = [1.0, 0.0, 0.0, 0.0]
left_rotations_count = 4
```

**Example for 2 left wrist trackers**:
```
left_hand_rotations = [
    1.0, 0.0, 0.0, 0.0,     // Tracker 0: [w, x, y, z]
    0.7071, 0.0, 0.7071, 0.0 // Tracker 1: [w, x, y, z] - 90° rotation around y
]
left_rotations_count = 8
```

---

## Data Validation Rules

The C++ implementation validates the following:

1. **Non-null pointers**: All four array pointers must be non-null
   - If any is NULL → returns `false`, logs error

2. **Positive counts**: All four counts must be > 0
   - If any ≤ 0 → returns `false`, logs error

3. **Position/rotation size consistency**:
   - `left_positions_count` must equal `left_rotations_count / 4 * 3`
   - Example: 1 tracker = 3 positions, 4 rotations
   - Example: 2 trackers = 6 positions, 8 rotations
   
4. **Matching hand sizes**:
   - Left and right can have different tracker counts (e.g., 1 left, 2 right)
   - But each hand's positions/rotations must be internally consistent

---

## C++ Implementation Flow

**File**: `vendor/manus/ManusHandTrackingPlugin.cpp`

### 1. C API Entry Point (`SendData` struct function)

```cpp
static bool SendData(
    const float* left_hand_positions,
    int left_positions_count,
    const float* left_hand_rotations,
    int left_rotations_count,
    const float* right_hand_positions,
    int right_positions_count,
    const float* right_hand_rotations,
    int right_rotations_count)
```

**Responsibilities**:
- Validate all inputs (null checks, positive counts)
- Convert C arrays to `std::vector<float>`
- Call C++ implementation: `tracker->send_hand_tracker_data(...)`
- Return true/false

### 2. C++ Implementation (`IsaacSimManusTracker::send_hand_tracker_data`)

```cpp
void send_hand_tracker_data(
    const std::vector<float>& left_hand_positions,
    const std::vector<float>& left_hand_rotations,
    const std::vector<float>& right_hand_positions,
    const std::vector<float>& right_hand_rotations)
```

**Responsibilities**:
- **Validate inputs** (empty checks, size consistency)
- **Log incoming data** (to stdout/stderr)
- **Generate mock positions** using sine wave (for testing)
- **Create TrackerData structs** for MANUS SDK
- **Call MANUS SDK**: `CoreSdk_SendDataForTrackers(tracker_array, count)`
- **Log results** (success/error)

### 3. Current Behavior (Mock Mode)

The C++ code currently **ignores the incoming data** and generates mock positions:

```cpp
float phase = (g_frame_counter / 30.0f) * 2.0f * 3.14159f;
float mock_x = 0.1f + 0.05f * std::sin(phase);
float mock_y = 0.0f;
float mock_z = 0.5f + 0.05f * std::sin(phase + 1.57f);
```

This is temporary for testing — the wrist positions will oscillate visibly even if Python passes bad data.

---

## How Python Should Call This

### Using ctypes (Standard Approach)

```python
import ctypes
import numpy as np

# Load the C API library
capi = ctypes.CDLL('./libIsaacSimHandTrackerCAPI.so.0')

# Define the function signature
capi.IsaacSimHandTracker_SendData.argtypes = [
    ctypes.POINTER(ctypes.c_float),  # left_hand_positions
    ctypes.c_int,                     # left_positions_count
    ctypes.POINTER(ctypes.c_float),  # left_hand_rotations
    ctypes.c_int,                     # left_rotations_count
    ctypes.POINTER(ctypes.c_float),  # right_hand_positions
    ctypes.c_int,                     # right_positions_count
    ctypes.POINTER(ctypes.c_float),  # right_hand_rotations
    ctypes.c_int                      # right_rotations_count
]
capi.IsaacSimHandTracker_SendData.restype = ctypes.c_bool

# Prepare data for 1 left wrist tracker, 1 right wrist tracker
left_pos = np.array([0.1, 0.0, 0.5], dtype=np.float32)
left_rot = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)  # identity
right_pos = np.array([-0.1, 0.0, 0.5], dtype=np.float32)
right_rot = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32)  # identity

# Call the C API
success = capi.IsaacSimHandTracker_SendData(
    left_pos.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 3,
    left_rot.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 4,
    right_pos.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 3,
    right_rot.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), 4
)

if success:
    print("Data sent successfully")
else:
    print("Failed to send data")
```

### Key Points for Python

1. **All counts must be exact**
   - If you have 1 tracker per hand: counts are **3, 4, 3, 4**
   - If you have 2 trackers per hand: counts are **6, 8, 6, 8**

2. **Array layout matters**
   - Positions: flatten as `[x0, y0, z0, x1, y1, z1, ...]`
   - Rotations: flatten as `[w0, x0, y0, z0, w1, x1, y1, z1, ...]`

3. **Data types**
   - Must be `float32` (C `float`)
   - Use `dtype=np.float32` explicitly

4. **Pointer handling**
   - Use `.ctypes.data_as(ctypes.POINTER(ctypes.c_float))`
   - Arrays must remain in scope during the call (numpy does this automatically)

---

## Error Scenarios

### What Causes Silent Failure (False Return)

| Scenario | Error Message | Location |
|----------|---------------|----------|
| Null pointer | "invalid input - null pointers provided" | SendData wrapper |
| Non-positive count | "invalid input - non-positive counts provided" | SendData wrapper |
| Tracker not initialized | "tracker not initialized" | SendData wrapper |
| Position count mismatch | "left hand rotation data size mismatch" | send_hand_tracker_data |
| Empty arrays | "invalid input - empty hand data arrays" | send_hand_tracker_data |
| MANUS SDK error | "failed to send tracker data to Manus Core, error code: X" | send_hand_tracker_data |

**All error messages go to `stderr`** — check your container's stderr output!

---

## Logging Output

When `send_hand_tracker_data()` is called, you'll see:

### To stdout:
```
=== Incoming Wrist Data ===
Left hand trackers: 1
  L_Hand_0 Position: [0.100000, 0.000000, 0.500000]
  L_Hand_0 Rotation: [1.000000, 0.000000, 0.000000, 0.000000]
Right hand trackers: 1
  R_Hand_0 Position: [-0.100000, 0.000000, 0.500000]
  R_Hand_0 Rotation: [1.000000, 0.000000, 0.000000, 0.000000]
===========================
send_hand_tracker_data: successfully sent 2 tracker(s) to Manus Core
```

### What to Check

1. **Are trackers being detected?** (Look for "Left hand trackers: N")
2. **Are positions/rotations being logged?** (If not, they might be filtered by validation)
3. **Is the send succeeding?** (Look for "successfully sent" message)

---

## Verification Checklist for Python Integration

- [ ] Python loads the library successfully
- [ ] Function signature matches (8 parameters, correct types)
- [ ] Arrays are `float32` dtype
- [ ] Counts are correct (3, 4 per hand, or 6, 8 for 2 trackers, etc.)
- [ ] Pointers are non-null
- [ ] Call returns `true`
- [ ] Logs appear on stdout/stderr
- [ ] Wrist positions in `ManusHandTrackerPrinter` output change (sine wave)

---

## Current Testing Mode

The C++ code currently generates sine-wave mock positions. To verify the Python→C++ communication works:

1. **Call `IsaacSimHandTracker_SendData()` with ANY valid data**
2. **Run `ManusHandTrackerPrinter`**
3. **Watch the WRIST positions oscillate** (not stay at [0, 0, 0])

If wrists stay at [0, 0, 0], the C++ function is not being called or validation is failing.

---

## Next Steps

To actually use the **incoming Python data** instead of mock sine waves:

In `vendor/manus/ManusHandTrackingPlugin.cpp`, change these lines in `send_hand_tracker_data()`:

**Current (mock mode)**:
```cpp
float mock_x = 0.1f + 0.05f * std::sin(phase);
```

**Proposed (use incoming data)**:
```cpp
position.x = left_hand_positions[i * 3 + 0];
```

But first, verify the Python side is calling the C API correctly using this interface guide.
