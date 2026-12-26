"""Where the build puts each file under prints/ (folders.py, the builder 2026-12-12: by body part, then left / right)."""

import pytest

from humanoid_cad.folders import TITLES, folder_for

CASES = {
  "H1_hip_roll_link_outer": "hip/left", "H11_hip_cable_bridge": "hip/left", "H7_hip_roll_axle_plate": "hip/left",
  "H1R_hip_roll_link_outer": "hip/right", "H11R_hip_cable_bridge": "hip/right",
  "H8_hip_pelvis_stub_top": "test-rigs/hip-stand", "H12_hip_vise_arm": "test-rigs/hip-stand",
  "H_hip_assembly": "hip",
  "T1_thigh_hip_outer": "leg/left", "T4D_thigh_knee_inner_100": "leg/left", "D3_shinD_inner": "leg/left",
  "D9a_heel_pad": "leg/left", "D15_crank_calf": "leg/left",
  "T4DR_thigh_knee_inner_100": "leg/right", "D9aR_heel_pad": "leg/right", "D1R_shinD_knee_outer": "leg/right",
  "L2_leg_D_assembly": "leg", "L_leg_D_with_hip": "leg",
  "T4_thigh_knee_inner": "test-rigs/leg-rig", "L2_rig_3_joints": "test-rigs/leg-rig",
  "C1_tolerance_coupon": "test-pieces", "C6a_6808_pocket_coupon": "test-pieces", "D20_petg_608_test": "test-pieces",
  "D12_printed_bolt_8x30": "test-pieces", "D17_printed_rod_outboard_132": "test-pieces",
  "S1_motor_seat": "test-rigs/motor-module", "T1_motor_tile": "test-rigs/motor-module", "K3_tpu_foot": "test-rigs/motor-module",
  "A1_lever_arm": "test-rigs/motor-module",
  "L4a_thigh_outer": "test-rigs/knee-test", "L4_knee_assembly": "test-rigs/knee-test", "L4f_printed_nut_snug": "test-rigs/knee-test",
  "X1_jetson_case_top": "electronics", "F1_fan_shroud": "electronics", "F1_on_knee": "electronics",
  "P1_pelvis_half_left": "pelvis", "P1R_pelvis_half_right": "pelvis", "P2R_pelvis_6808_block_right": "pelvis",
  "P3_pelvis_deck": "pelvis", "P_pelvis_views": "pelvis", "P4_leash_bracket": "pelvis/leash-sensor",
  "P9_leash_axle_spacer": "pelvis/leash-sensor", "E1_power_tile": "test-rigs/motor-module",
  "P10_pelvis_dock_bracket": "pelvis", "B1_dock_cradle": "dock", "B7_dock_pin_sleeve": "dock", "B_dock_views": "dock",
  "B5_dock_gusset": "dock/free-stand", "B6_dock_corner": "dock/free-stand",
  "B_dock_free_stand": "dock/free-stand",
  "N1_head_front": "head", "N4_head_back": "head", "N_face_views": "head", "N_face_eyes": "head",
  "G1a_finger_proximal_top": "hand/index-finger", "G4b_finger_middle_pad": "hand/index-finger",
  "G_finger_views": "hand/index-finger", "G6a_finger_palm_top": "test-rigs/finger-stand",
  "G10_finger_bar": "test-rigs/finger-stand",
  "V1_rover_drive_deck": "rover", "V3_rover_lidar_mast": "rover", "V_rover_assembly": "rover",
}


@pytest.mark.parametrize("name,folder", CASES.items())
def test_folder(name, folder):
  assert folder_for(name) == folder


def test_every_folder_has_a_title():
  assert set(CASES.values()) <= set(TITLES)


def test_unknown_names_stop_the_build():
  with pytest.raises(ValueError):
    folder_for("Z9_something_new")
  with pytest.raises(ValueError):  # a right-hand part with no left/right folder
    folder_for("C1R_tolerance_coupon")
