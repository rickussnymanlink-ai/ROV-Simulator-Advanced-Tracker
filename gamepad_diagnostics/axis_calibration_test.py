"""
axis_calibration_test.py

Standalone diagnostic tool for mapping a gamepad's raw pygame joystick
axis indices to physical stick movements, and checking whether that
mapping changes when the controller's digital/analog "Mode" button is
toggled. This script is completely independent of any game engine or
project -- it only talks to pygame's joystick module.

Windows-only: uses msvcrt for non-blocking "press Enter to stop
recording" detection while sampling axes in the background.

Usage:
    python axis_calibration_test.py

Dependencies:
    pip install pygame
"""

import os
import sys
import time

try:
    import msvcrt
except ImportError:
    print("This script requires Windows (it uses msvcrt for non-blocking key detection).")
    sys.exit(1)

try:
    import pygame
except ImportError:
    print("pygame is required but not installed.")
    print("Install it with:  pip install pygame")
    sys.exit(1)


# Axis values within +/- this are treated as exactly 0 -- filters idle
# stick jitter/drift so it never gets misread as real movement.
DEADZONE = 0.05

# How often we sample axis values while recording a step.
SAMPLE_HZ = 30

# An axis has to move at least this far from center (after deadzone)
# before we consider it a genuine, deliberate push rather than noise.
# Also used to find the first "real" push in a step, to work out which
# physical direction (the one named first in the step's instruction)
# corresponds to a positive raw axis value.
SIGNIFICANT_THRESHOLD = 0.3

# Right-stick-only tie-breaking (see analyze_step): two axes both
# clearing this are flagged as an explicit tie, and the winning axis
# must lead the runner-up by at least DOMINANCE_RATIO to be reported
# with confidence rather than flagged ambiguous.
TIE_THRESHOLD = 1.5
DOMINANCE_RATIO = 1.3

RESULTS_FILENAME = "calibration_results.txt"

# Each step asks the pilot to push in TWO opposite directions during a
# single recording (first the direction named first, then the other),
# then return to center. Comparing which sign shows up FIRST in the
# recorded samples is how we work out whether a positive axis value
# means "forward" or "backward" (etc.) for this specific hardware.
#
# check_dominance is only set for the RIGHT stick steps, per the
# tie/dominance requirement -- left stick steps just report the
# largest-range axis as before, uncontested.
STEPS = [
	{
		"key": "right_fb",
		"label": "RIGHT stick FORWARD/BACK",
		"instruction": "Move the RIGHT stick FORWARD (away from you), then BACKWARD (toward you), then let it return to center.",
		"first_direction_name": "forward",
		"second_direction_name": "backward",
		"check_dominance": True,
	},
	{
		"key": "right_lr",
		"label": "RIGHT stick LEFT/RIGHT",
		"instruction": "Move the RIGHT stick RIGHT, then LEFT, then let it return to center.",
		"first_direction_name": "right",
		"second_direction_name": "left",
		"check_dominance": True,
	},
	{
		"key": "left_fb",
		"label": "LEFT stick FORWARD/BACK",
		"instruction": "Move the LEFT stick FORWARD (away from you), then BACKWARD (toward you), then let it return to center.",
		"first_direction_name": "forward",
		"second_direction_name": "backward",
	},
	{
		"key": "left_lr",
		"label": "LEFT stick LEFT/RIGHT",
		"instruction": "Move the LEFT stick RIGHT, then LEFT, then let it return to center.",
		"first_direction_name": "right",
		"second_direction_name": "left",
	},
]

# Button/D-pad/trigger calibration round, run once after both axis
# rounds. label doubles as the on-screen instruction subject ("Press
# {label}, then release.").
BUTTON_STEPS = [
	{"key": "face_1", "label": "Face button 1 (top-left of the 4 main face buttons)"},
	{"key": "face_2", "label": "Face button 2 (top-right)"},
	{"key": "face_3", "label": "Face button 3 (bottom-left)"},
	{"key": "face_4", "label": "Face button 4 (bottom-right)"},
	{"key": "l1", "label": "L1 (left shoulder)"},
	{"key": "l2", "label": "L2 (left trigger)"},
	{"key": "r1", "label": "R1 (right shoulder)"},
	{"key": "r2", "label": "R2 (right trigger)"},
	{"key": "dpad_up", "label": "D-pad Up"},
	{"key": "dpad_down", "label": "D-pad Down"},
	{"key": "dpad_left", "label": "D-pad Left"},
	{"key": "dpad_right", "label": "D-pad Right"},
]


def detect_joysticks():
	"""Initialize pygame's joystick module and print every connected
	device's name, GUID, axis count, and button count."""
	pygame.init()
	pygame.joystick.init()

	count = pygame.joystick.get_count()
	print(f"Found {count} joystick(s).")

	joysticks = []
	for i in range(count):
		js = pygame.joystick.Joystick(i)
		js.init()
		print(
			f"  [{i}] {js.get_name()}  "
			f"guid={js.get_guid()}  "
			f"axes={js.get_numaxes()}  "
			f"buttons={js.get_numbuttons()}"
		)
		joysticks.append(js)
	return joysticks


def record_step(joystick, num_axes, step):
	"""Prompt for one calibration step, record all axis values at
	~30Hz between the two Enter presses, then analyze the result."""
	print()
	print(f"--- {step['label']} ---")
	print(step["instruction"])
	input("Press ENTER to START recording...")
	print("Recording... perform the movement now, then press ENTER to STOP.")

	interval = 1.0 / SAMPLE_HZ
	start_time = time.perf_counter()
	samples = []  # list of (elapsed_seconds, [axis values after deadzone])

	while True:
		pygame.event.pump()
		raw = [joystick.get_axis(i) for i in range(num_axes)]
		cleaned = [0.0 if abs(v) < DEADZONE else v for v in raw]
		samples.append((time.perf_counter() - start_time, cleaned))

		if msvcrt.kbhit():
			key = msvcrt.getch()
			if key in (b"\r", b"\n"):
				break

		time.sleep(interval)

	print(f"Recorded {len(samples)} samples.")
	return analyze_step(samples, num_axes, step)


def analyze_step(samples, num_axes, step):
	"""Find which axis moved the most during a recorded step, and
	work out which physical direction a positive value corresponds
	to on that axis. For steps with check_dominance set (the RIGHT
	stick steps), also flag outright ties and cases where the winner
	doesn't clearly stand out from the runner-up, rather than
	silently picking one."""
	mins = [float("inf")] * num_axes
	maxs = [float("-inf")] * num_axes
	for _, values in samples:
		for i, v in enumerate(values):
			if v < mins[i]:
				mins[i] = v
			if v > maxs[i]:
				maxs[i] = v
	ranges = [maxs[i] - mins[i] for i in range(num_axes)]

	print("Axis ranges this step:")
	for i in range(num_axes):
		print(f"  axis {i}: min={mins[i]:+.3f} max={maxs[i]:+.3f} range={ranges[i]:.3f}")

	ranked = sorted(range(num_axes), key=lambda i: ranges[i], reverse=True)
	winner = ranked[0]
	runner_up = ranked[1] if len(ranked) > 1 else None
	top_range = ranges[winner]
	runner_up_range = ranges[runner_up] if runner_up is not None else 0.0

	if top_range < SIGNIFICANT_THRESHOLD:
		print(
			f"WARNING: no axis showed significant movement "
			f"(best was axis {winner}, range {top_range:.3f}). Did you move the stick?"
		)

	ambiguous = False
	if step.get("check_dominance"):
		tied_pairs = [
			(i, j)
			for i in range(num_axes)
			for j in range(i + 1, num_axes)
			if ranges[i] > TIE_THRESHOLD and ranges[j] > TIE_THRESHOLD
		]
		for i, j in tied_pairs:
			print(
				f"TIE DETECTED between axis {i} and axis {j} -- dominant axis is "
				f"ambiguous, repeat this step pushing the stick to the extreme in "
				f"ONLY one direction."
			)
			ambiguous = True

		if runner_up_range > 0 and top_range < DOMINANCE_RATIO * runner_up_range:
			print(
				f"WARNING: axis {winner} (range {top_range:.3f}) is not clearly "
				f"dominant over axis {runner_up} (range {runner_up_range:.3f}) -- "
				f"ratio {top_range / runner_up_range:.2f}x is below the required "
				f"{DOMINANCE_RATIO}x. Flagging as ambiguous rather than guessing."
			)
			ambiguous = True

	# Whichever sign shows up FIRST in time, on the winning axis, once
	# it clears SIGNIFICANT_THRESHOLD, is assumed to be the step's
	# first-named direction (e.g. "forward" or "right").
	first_sign = None
	for _, values in samples:
		v = values[winner]
		if abs(v) > SIGNIFICANT_THRESHOLD:
			first_sign = 1 if v > 0 else -1
			break

	if first_sign is None:
		positive_meaning = "unknown"
		negative_meaning = "unknown"
	elif first_sign > 0:
		positive_meaning = step["first_direction_name"]
		negative_meaning = step["second_direction_name"]
	else:
		positive_meaning = step["second_direction_name"]
		negative_meaning = step["first_direction_name"]

	result = {
		"axis": winner,
		"min": mins[winner],
		"max": maxs[winner],
		"range": top_range,
		"positive_means": positive_meaning,
		"negative_means": negative_meaning,
		"ambiguous": ambiguous,
	}
	tag = "  [AMBIGUOUS]" if ambiguous else ""
	print(f"--> Detected axis {winner}: positive = {positive_meaning}, negative = {negative_meaning}{tag}")
	return result


def run_round(joystick, num_axes, round_label):
	"""Run all four calibration steps once, then flag any axis that
	got detected for more than one step (a sign something's wrong --
	e.g. two sticks are being read as the same physical axis)."""
	print()
	print("=" * 60)
	print(f"CALIBRATION ROUND: {round_label}")
	print("=" * 60)

	results = {}
	for step in STEPS:
		results[step["key"]] = record_step(joystick, num_axes, step)

	axis_to_keys = {}
	for key, res in results.items():
		axis_to_keys.setdefault(res["axis"], []).append(key)
	for axis, keys in axis_to_keys.items():
		if len(keys) > 1:
			print(
				f"WARNING: same axis detected in multiple steps ({round_label}): "
				f"axis {axis} used by {', '.join(keys)}"
			)

	return results


def record_button_step(joystick, num_buttons, num_hats, step):
	"""Prompt for one button/D-pad/trigger step, recording every
	button index and hat value seen while running, then analyze it.
	Handles the D-pad reporting as either 4 separate buttons or a
	single hat (get_hat() tuple like (0, 1)) -- whichever this
	specific controller actually does."""
	print()
	print(f"--- {step['label']} ---")
	print(f"Press {step['label']}, then release.")
	input("Press ENTER to START recording...")
	print("Recording... press it now, then press ENTER to STOP.")

	interval = 1.0 / SAMPLE_HZ
	button_seen = [False] * num_buttons
	hat_seen = set()  # set of (hat_index, (x, y)) for every non-centered hat value observed

	while True:
		pygame.event.pump()
		for b in range(num_buttons):
			if joystick.get_button(b):
				button_seen[b] = True
		for h in range(num_hats):
			hat_value = joystick.get_hat(h)
			if hat_value != (0, 0):
				hat_seen.add((h, hat_value))

		if msvcrt.kbhit():
			key = msvcrt.getch()
			if key in (b"\r", b"\n"):
				break

		time.sleep(interval)

	pressed_buttons = [b for b, seen in enumerate(button_seen) if seen]
	return analyze_button_step(pressed_buttons, sorted(hat_seen), step)


def analyze_button_step(pressed_buttons, hat_events, step):
	"""Report whatever buttons/hat values were seen during a button
	step -- doesn't guess when the result is ambiguous (nothing
	detected, or more than one control fired)."""
	print(f"Buttons that registered as pressed: {pressed_buttons if pressed_buttons else '(none)'}")
	print(f"Hat events observed: {hat_events if hat_events else '(none)'}")

	if not pressed_buttons and not hat_events:
		print(f"WARNING: no button press or hat movement detected for {step['label']}.")
	if len(pressed_buttons) > 1:
		print(f"WARNING: multiple buttons registered ({pressed_buttons}) -- unclear which is {step['label']}.")
	if len(hat_events) > 1:
		print(f"WARNING: multiple hat values registered ({hat_events}) -- unclear which is {step['label']}.")

	if pressed_buttons:
		print(f"--> Detected button index: {pressed_buttons}")
	if hat_events:
		print(f"--> Detected hat: {hat_events}")

	return {"buttons": pressed_buttons, "hats": hat_events}


def run_button_round(joystick):
	"""Run the full button/D-pad/trigger step sequence once (not
	repeated for the Mode toggle -- only the axis rounds are), then
	flag any button/hat value that got detected for more than one
	step."""
	num_buttons = joystick.get_numbuttons()
	num_hats = joystick.get_numhats()
	print()
	print("=" * 60)
	print("CALIBRATION ROUND: Buttons / D-pad / Triggers")
	print(f"(this controller reports {num_buttons} button(s) and {num_hats} hat(s))")
	print("=" * 60)

	results = {}
	for step in BUTTON_STEPS:
		results[step["key"]] = record_button_step(joystick, num_buttons, num_hats, step)

	for assignment, keys in _button_assignment_collisions(results).items():
		print(f"WARNING: same {_format_assignment(assignment)} detected in multiple steps: {', '.join(keys)}")

	return results


def _button_assignment_collisions(results):
	"""Map each (kind, ...) control assignment to the list of step
	keys that reported it, keeping only assignments used by more than
	one step -- shared logic between the live per-round warning and
	the final summary text."""
	assignment_to_keys = {}
	for key, res in results.items():
		for b in res["buttons"]:
			assignment_to_keys.setdefault(("button", b), []).append(key)
		for h, hat_value in res["hats"]:
			assignment_to_keys.setdefault(("hat", h, hat_value), []).append(key)
	return {assignment: keys for assignment, keys in assignment_to_keys.items() if len(keys) > 1}


def _format_assignment(assignment):
	if assignment[0] == "button":
		return f"button {assignment[1]}"
	return f"hat {assignment[1]} value {assignment[2]}"


def build_summary_text(pre_results, post_results, button_results):
	"""Build the exact text used for both the console printout and
	the calibration_results.txt file, so the two never drift apart."""
	lines = []
	lines.append("Gamepad Axis Calibration Results")
	lines.append("=" * 60)

	for round_label, results in (
		("BEFORE Mode toggle", pre_results),
		("AFTER Mode toggle", post_results),
	):
		lines.append("")
		lines.append(round_label + ":")
		for step in STEPS:
			res = results[step["key"]]
			tag = " [AMBIGUOUS]" if res.get("ambiguous") else ""
			lines.append(
				f"  {step['label']:28s} -> axis {res['axis']}, "
				f"positive={res['positive_means']}, negative={res['negative_means']} "
				f"(range={res['range']:.3f}){tag}"
			)

		axis_to_keys = {}
		for key, res in results.items():
			axis_to_keys.setdefault(res["axis"], []).append(key)
		dupes = {axis: keys for axis, keys in axis_to_keys.items() if len(keys) > 1}
		if dupes:
			lines.append("  WARNING: same axis detected in multiple steps:")
			for axis, keys in dupes.items():
				lines.append(f"    axis {axis}: {', '.join(keys)}")

	lines.append("")
	lines.append("Buttons / D-pad / Triggers:")
	for step in BUTTON_STEPS:
		res = button_results[step["key"]]
		parts = []
		if res["buttons"]:
			parts.append("button " + ", ".join(str(b) for b in res["buttons"]))
		if res["hats"]:
			parts.append("hat " + ", ".join(f"{h}={hat_value}" for h, hat_value in res["hats"]))
		detected = "; ".join(parts) if parts else "NOT DETECTED"
		lines.append(f"  {step['label']:45s} -> {detected}")

	dupes = _button_assignment_collisions(button_results)
	if dupes:
		lines.append("  WARNING: same button/hat detected in multiple steps:")
		for assignment, keys in dupes.items():
			lines.append(f"    {_format_assignment(assignment)}: {', '.join(keys)}")

	return "\n".join(lines)


def main():
	joysticks = detect_joysticks()
	if not joysticks:
		print("No joystick detected. Plug in the controller and try again.")
		return
	if len(joysticks) > 1:
		print("Multiple joysticks detected -- using joystick [0] for calibration.")
	joystick = joysticks[0]
	num_axes = joystick.get_numaxes()

	print()
	print("Starting calibration -- BEFORE toggling the Mode button.")
	pre_results = run_round(joystick, num_axes, "BEFORE Mode toggle")

	print()
	print("=" * 60)
	input("Now TOGGLE the controller's Mode button (analog/digital switch), then press ENTER to continue...")
	print("=" * 60)

	print()
	print("Starting calibration -- AFTER toggling the Mode button.")
	post_results = run_round(joystick, num_axes, "AFTER Mode toggle")

	print()
	print("Starting button/D-pad/trigger calibration.")
	button_results = run_button_round(joystick)

	summary = build_summary_text(pre_results, post_results, button_results)
	print()
	print(summary)

	out_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), RESULTS_FILENAME)
	with open(out_path, "w") as f:
		f.write(summary + "\n")
	print()
	print(f"Results written to {out_path}")


if __name__ == "__main__":
	main()
