"""Read-only analysis of CSV logs produced by rigid_tracker_poc."""

from .schema import ExperimentData, PoseSeries, SchemaError, load_experiment_csv

__all__ = ["ExperimentData", "PoseSeries", "SchemaError", "load_experiment_csv"]
