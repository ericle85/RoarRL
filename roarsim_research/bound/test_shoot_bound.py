import numpy as np

from shoot_bound import reference


def test_reference_uses_short_closing_segment(tmp_path):
    corridor = tmp_path / 'corridor.npz'
    solution = tmp_path / 'solution.npz'
    np.savez(corridor, spacing=1., p=[[0., 0.], [1., 0.], [.5, 0.]],
             t=np.tile([-1., 0.], (3, 1)), n=np.tile([0., 1.], (3, 1)))
    np.savez(solution, length=2.5, s0=0., s=[0., 2., 2.25, 2.5],
             x=np.array([[0., 0., 1., 0.]] * 4).T, time=[0., .1, .2, .3])

    seconds, targets = reference(corridor, solution, 1.)

    assert seconds == .3
    np.testing.assert_allclose(targets[4], [.25, 0., -1., 0.], atol=1e-12)
