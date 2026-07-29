from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np


Array = np.ndarray
Sequence = tuple[Array, Array]


@dataclass(frozen=True, slots=True)
class VarxConfig:
    na: int
    nb: int
    ridge: float
    include_inputs: bool = True

    def __post_init__(self) -> None:
        if self.na < 1 or self.nb < 0 or self.ridge < 0:
            raise ValueError("na, nb and ridge must be non-negative with na >= 1")
        if not self.include_inputs and self.nb:
            raise ValueError("a VAR model has no input lags")


@dataclass(frozen=True, slots=True)
class VarxModel:
    config: VarxConfig
    coefficients: Array
    y_mean: Array
    y_scale: Array
    u_mean: Array | None
    u_scale: Array | None
    design_rank: int
    design_condition: float

    def predict(self, y_lags: Array, u_lags: Array | None = None) -> Array:
        if y_lags.shape != (self.config.na, 2):
            raise ValueError("y_lags must be newest-first with shape (na, 2)")
        values = [1.0, *((y_lags - self.y_mean) / self.y_scale).ravel()]
        if self.config.include_inputs:
            if u_lags is None or u_lags.shape != (self.config.nb + 1, 2):
                raise ValueError("u_lags must be newest-first with shape (nb + 1, 2)")
            assert self.u_mean is not None and self.u_scale is not None
            values.extend(((u_lags - self.u_mean) / self.u_scale).ravel())
        predicted = np.asarray(values) @ self.coefficients
        return predicted * self.y_scale + self.y_mean

    def spectral_radius(self) -> float:
        top = [self.coefficients[1 + 2 * i:3 + 2 * i].T for i in range(self.config.na)]
        companion = np.zeros((2 * self.config.na, 2 * self.config.na))
        companion[:2, :] = np.hstack(top)
        if self.config.na > 1:
            companion[2:, :-2] = np.eye(2 * (self.config.na - 1))
        return float(np.max(np.abs(np.linalg.eigvals(companion))))


def fit_varx(sequences: Iterable[Sequence], config: VarxConfig) -> VarxModel:
    checked = _checked_sequences(sequences, config)
    ys = np.concatenate([y for y, _ in checked])
    us = np.concatenate([u for _, u in checked])
    y_mean, y_scale = _normalizer(ys)
    u_mean, u_scale = _normalizer(us) if config.include_inputs else (None, None)
    rows, targets = _design_rows(checked, config, y_mean, y_scale, u_mean, u_scale)
    rank = int(np.linalg.matrix_rank(rows))
    if rank != rows.shape[1]:
        raise ValueError(f"rank-deficient VARX design: rank={rank}, columns={rows.shape[1]}")
    penalty = np.eye(rows.shape[1]) * config.ridge
    penalty[0, 0] = 0.0
    coefficients = np.linalg.solve(rows.T @ rows + penalty, rows.T @ targets)
    return VarxModel(
        config, coefficients, y_mean, y_scale, u_mean, u_scale,
        rank, float(np.linalg.cond(rows)),
    )


def one_step_rmse(model: VarxModel, sequences: Iterable[Sequence]) -> float:
    errors = np.vstack(one_step_residuals(model, sequences))
    return float(np.sqrt(np.mean(errors * errors)))


def free_run_rmse(model: VarxModel, sequences: Iterable[Sequence]) -> float:
    errors = np.vstack(_prediction_error_sequences(model, sequences, free_run=True))
    return float(np.sqrt(np.mean(errors * errors)))


def one_step_residuals(model: VarxModel, sequences: Iterable[Sequence]) -> list[Array]:
    return _prediction_error_sequences(model, sequences, free_run=False)


def residual_acf_rms(
    model: VarxModel, sequences: Iterable[Sequence], max_lag: int = 20,
) -> float:
    if max_lag < 1:
        raise ValueError("max_lag must be positive")
    numerator = np.zeros((max_lag, 2))
    denominator = np.zeros(2)
    for errors in one_step_residuals(model, sequences):
        centered = errors - errors.mean(axis=0)
        denominator += np.sum(centered * centered, axis=0)
        for lag in range(1, min(max_lag + 1, len(centered))):
            numerator[lag - 1] += np.sum(centered[:-lag] * centered[lag:], axis=0)
    acf = np.divide(numerator, denominator, out=np.zeros_like(numerator), where=denominator > 0)
    return float(np.sqrt(np.mean(acf * acf)))


def _checked_sequences(sequences: Iterable[Sequence], config: VarxConfig) -> list[Sequence]:
    minimum = max(config.na, config.nb) + 1
    checked: list[Sequence] = []
    for y, u in sequences:
        y = np.asarray(y, dtype=float)
        u = np.asarray(u, dtype=float)
        if y.ndim != 2 or u.shape != y.shape or y.shape[1:] != (2,) or len(y) < minimum:
            raise ValueError("each sequence must contain matching finite (n, 2) y and u arrays")
        if not np.isfinite(y).all() or not np.isfinite(u).all():
            raise ValueError("VARX sequences must be finite")
        checked.append((y, u))
    if not checked:
        raise ValueError("at least one VARX sequence is required")
    return checked


def _normalizer(values: Array) -> tuple[Array, Array]:
    mean = values.mean(axis=0)
    scale = values.std(axis=0)
    return mean, np.where(scale > 1e-8, scale, 1.0)


def _design_rows(
    sequences: list[Sequence], config: VarxConfig, y_mean: Array, y_scale: Array,
    u_mean: Array | None, u_scale: Array | None,
) -> tuple[Array, Array]:
    features: list[Array] = []
    targets: list[Array] = []
    start = max(config.na, config.nb)
    for y, u in sequences:
        y_scaled = (y - y_mean) / y_scale
        u_scaled = (u - u_mean) / u_scale if config.include_inputs else None
        for index in range(start, len(y)):
            row = [1.0, *y_scaled[index - config.na:index][::-1].ravel()]
            if config.include_inputs:
                assert u_scaled is not None
                row.extend(u_scaled[index - config.nb:index + 1][::-1].ravel())
            features.append(np.asarray(row))
            targets.append(y_scaled[index])
    return np.vstack(features), np.vstack(targets)


def _prediction_error_sequences(
    model: VarxModel, sequences: Iterable[Sequence], *, free_run: bool,
) -> list[Array]:
    errors: list[Array] = []
    for y, u in _checked_sequences(sequences, model.config):
        predicted = y.copy()
        start = max(model.config.na, model.config.nb)
        for index in range(start, len(y)):
            history = predicted if free_run else y
            y_lags = history[index - model.config.na:index][::-1]
            u_lags = u[index - model.config.nb:index + 1][::-1] if model.config.include_inputs else None
            predicted[index] = model.predict(y_lags, u_lags)
        errors.append(predicted[start:] - y[start:])
    return errors
