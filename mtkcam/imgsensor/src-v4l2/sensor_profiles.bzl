# SPDX-License-Identifier: GPL-2.0-only
"""Required sensor registrations for boards using the src-v4l2 imgsensor target."""

# The target may also register available optional donor sensors from BUILD.bazel.
# For a new board using this target, add its required sensors here; use [] if
# explicitly relying on donor/external subdrivers only. Do not inherit X6871.
_BOARD_REQUIRED = {
    "x6871": [
        "s5khm6sx_mipi_raw",
        "gc32e1_mipi_raw",
        "gc02m3_mipi_raw",
        "gc02m3macro_mipi_raw",
    ],
}

def _required(device):
    if device not in _BOARD_REQUIRED:
        fail("No src-v4l2 imgsensor profile for TARGET_DEVICE={}; declare its required sensors".format(device))
    return _BOARD_REQUIRED[device]

def imgsensor_candidates(device, optional_drivers):
    """Return allowed names, not a probing or registration order."""
    return _required(device) + optional_drivers

def checked_imgsensor_entries(device, registered, sources):
    """Preserve existing discovery order; fail if a required subdriver is silently omitted."""
    parents = {path.split("/")[-2]: True for path in sources}
    for name in _required(device):
        matches = [entry for entry in registered if entry == name]
        if len(matches) != 1 or name not in parents:
            fail("TARGET_DEVICE={}: required sensor {} needs exactly one registration (got {}) and matching C source".format(
                device,
                name,
                len(matches),
            ))
    return registered
