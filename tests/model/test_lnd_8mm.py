import numpy as np

from leonardo.model.instruments.lnd_8mm import LND_8MM_COUPLING_MATRIX, LargeNeedleDriver8mm


def test_lnd_coupling_matrix_shape() -> None:
    assert LND_8MM_COUPLING_MATRIX.shape == (4, 4)


def test_lnd_disk_tool_round_trip() -> None:
    instrument = LargeNeedleDriver8mm()
    disk_state = np.array([0.1, -0.2, 0.3, -0.4])
    tool_state = instrument.disk_to_tool(disk_state)
    assert np.allclose(instrument.tool_to_disk(tool_state), disk_state)


def test_lnd_known_roll_mapping() -> None:
    instrument = LargeNeedleDriver8mm()
    tool_state = instrument.disk_to_tool([1.0, 0.0, 0.0, 0.0])
    assert np.isclose(tool_state[0], -1.56323325)

