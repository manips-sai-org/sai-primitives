"""Prepare the example-local hierarchy correction without editing core sources."""
import pathlib
import sys

source, destination = map(pathlib.Path, sys.argv[1:])
text = source.read_text()
old = "_svd_V = _svd_solver.matrixV();"
new = """// A dynamically consistent projector is not Euclidean symmetric.
    // The SVD right vectors of J*N lie in range(N.transpose()), whereas
    // classification must perturb along attainable velocities in range(N).
    // J*N*N*v = J*N*v, so map each direction back before normalization.
    _svd_V = N_prec * _svd_solver.matrixV();
    for (int column = 0; column < _svd_V.cols(); ++column) {
        VectorXd direction = _svd_V.col(column);
        safeNormalize(direction);
        _svd_V.col(column) = direction;
    }"""
if text.count(old) != 1:
    raise SystemExit("SingularityHandler source changed; review the local correction")
prepared = text.replace(old, new)
if not destination.exists() or destination.read_text() != prepared:
    destination.write_text(prepared)
