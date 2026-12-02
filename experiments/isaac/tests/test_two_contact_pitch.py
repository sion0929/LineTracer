import json
import math
import struct

import pytest

from experiments.isaac import drive_core as drive


RAMP = dict(x=[0, 1, 1.44, 2.44], y=[-0.3, 0.3], height_m=0.1)
REST = math.atan2(0.001, 0.177)


@pytest.fixture
def two_contact(monkeypatch):
    monkeypatch.setenv("ISAAC_PITCH_MODEL", "two_contact")
    monkeypatch.delenv("ISAAC_CASTER_X", raising=False)
    monkeypatch.delenv("ISAAC_CASTER_GAP", raising=False)


@pytest.mark.parametrize(("x", "axle_height", "rise"), [
    (-0.1, 0.0, 0.0),           # both contacts on the flat
    (0.0885, 0.00885, 0.00885), # halfway from flat to uphill
    (0.177, 0.0177, 0.0177),    # rear contact reaches the foot
    (0.5, 0.05, 0.0177),        # both contacts on the uphill slope
    (1.0, 0.1, 0.0177),         # axle reaches the deck, rear still uphill
    (1.0885, 0.1, 0.00885),     # halfway from uphill to deck
    (1.177, 0.1, 0.0),          # rear reaches the deck
    (1.44, 0.1, 0.0),           # axle reaches descent crest
    (1.5285, 0.09115, -0.00885),
    (1.617, 0.0823, -0.0177),   # rear reaches descent crest
    (2.44, 0.0, -0.0177),       # axle reaches the exit foot
    (2.5285, 0.0, -0.00885),
    (2.617, 0.0, 0.0),          # rear reaches the exit foot
])
def test_two_contact_hill_phases(two_contact, x, axle_height, rise):
    clearance = 0.02
    pose, _ = drive.advance(drive.Pose(x, 0, 0, 0, 0), drive.Command(0, 0), [RAMP], clearance)
    assert pose.pitch == pytest.approx(math.atan2(rise + 0.001, 0.177))
    assert pose.z == pytest.approx(clearance + axle_height)


def test_caster_settings_and_yaw(two_contact, monkeypatch):
    monkeypatch.setenv("ISAAC_CASTER_X", "-0.25")
    monkeypatch.setenv("ISAAC_CASTER_GAP", "0")
    ramp = dict(x0=0, y0=0, heading=math.pi / 2, up=1, deck=0.44, down=1,
                height_m=0.1)
    assert drive.ground_pitch([ramp], 0, 0.5, math.pi / 2) == pytest.approx(math.atan(0.1))
    assert drive.ground_pitch([ramp], 0, 0.5, -math.pi / 2) == pytest.approx(-math.atan(0.1))
    assert drive.ground_pitch([ramp], 0, 0.125, math.pi / 2) == pytest.approx(math.atan(0.05))


@pytest.mark.parametrize("mode", ["none", "offset:5"])
def test_map_start_advance_and_replay(two_contact, tmp_path, mode):
    path = tmp_path / "hill.json"
    path.write_text(json.dumps(dict(
        start_pose=[-0.5, 0, 0.02, 0, 0, 0], ramps=[RAMP],
        centerline=[[-0.5, 0], [3, 0]], arc_m=[0, 3.5],
    )))
    track = drive.load_map(str(path))
    assert track.start == drive.Pose(-0.5, 0, 0.02, REST, 0)
    score = drive.Score(track.centerline, track.arc, 30)
    replay = drive.Replay(score, track.ramps, track.clearance, 0.2, mode)
    assert (replay.trajectory is None) == (mode == "none")
    replay_pose, _ = replay.at_tick(200)
    pose, _ = drive.advance(replay_pose, drive.Command(0, 0), track.ramps, track.clearance)
    expected = math.atan2(0.1 * 0.177 + 0.001, 0.177)
    assert pose == replay_pose
    assert pose.pitch == pytest.approx(expected)
    assert pose.z == pytest.approx(0.02 + 0.1 * pose.x)


def test_drive_sends_renderer_pitch_as_imu_attitude(two_contact, monkeypatch):
    monkeypatch.delenv("ISAAC_NOISE", raising=False)
    command = drive.COMMAND_PACKET.pack(drive.COMMAND_MAGIC, 0, 0.0, 0.0)
    frames = []
    poses = []

    class Peer:
        def sendall(self, data):
            if len(data) == drive.FRAME_HEADER.size:
                frames.append(drive.FRAME_HEADER.unpack(data))

        def recv_into(self, buffer):
            buffer[:] = command
            return len(command)

    def render(pose, tick):
        poses.append(pose)
        return bytes(drive.FRAME_BYTES)

    start = drive.Pose(0.5, 0, 0.07, drive.ground_pitch([RAMP], 0.5, 0, 0), 0)
    score = drive.Score([(0.5, 0), (3, 0)], [0, 2.5], 0)
    assert drive.drive(Peer(), render, start, [RAMP], score, clearance=0.02) == "time limit"
    ix, iy, iz, iw = frames[0][12:16]
    assert -math.asin(2 * (iw * iy - iz * ix)) == pytest.approx(poses[0].pitch)
    assert poses[0].pitch == pytest.approx(math.atan2(0.0177 + 0.001, 0.177))
    assert struct.pack("!d", frames[0][5]) == struct.pack("!d", poses[0].z)
