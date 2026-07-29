import numpy as np

from aura import VarxConfig, fit_varx, free_run_rmse, one_step_rmse


def test_mimo_varx_recovers_stable_two_axis_dynamics():
    rng = np.random.default_rng(7)
    u = rng.normal(size=(300, 2))
    y = np.zeros((300, 2))
    ar = np.array([[0.55, 0.08], [-0.04, 0.42]])
    current_input = np.array([[0.32, -0.10], [0.06, 0.28]])
    previous_input = np.array([[0.08, 0.03], [-0.02, 0.05]])
    bias = np.array([0.04, -0.03])
    for index in range(1, len(y)):
        y[index] = y[index - 1] @ ar + u[index] @ current_input + u[index - 1] @ previous_input + bias

    model = fit_varx([(y, u)], VarxConfig(na=1, nb=1, ridge=0.0))

    assert model.design_rank == model.coefficients.shape[0]
    assert model.spectral_radius() < 1.0
    assert one_step_rmse(model, [(y, u)]) < 1e-10
    assert free_run_rmse(model, [(y, u)]) < 1e-9


def test_var_model_does_not_require_constant_hover_commands_to_be_identifiable():
    samples = np.arange(60, dtype=float)
    y = np.column_stack((np.sin(samples / 3.0), np.cos(samples / 4.0)))
    u = np.zeros_like(y)

    model = fit_varx([(y, u)], VarxConfig(na=1, nb=0, ridge=1e-4, include_inputs=False))

    assert model.u_mean is None
