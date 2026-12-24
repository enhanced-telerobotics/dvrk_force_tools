"""Load portable force checkpoints and run causal inference."""

from collections import deque

import numpy as np
import torch
from torch import nn

from .tools import model_id


MAX_INTERPOLATION_PERIODS = 3
# ROS epoch times converted to float seconds can lose sub-microsecond precision.
TIMESTAMP_ROUNDING_NS = 512


class FCNModel(nn.Module):
    def __init__(self, width, hidden_size, num_layers, dropout):
        super().__init__()
        if num_layers < 1:
            raise ValueError('FCN num_layers must be at least 1')
        layers = []
        for _ in range(num_layers - 1):
            layers.extend([nn.Linear(width, hidden_size), nn.ReLU(), nn.Dropout(dropout)])
            width = hidden_size
        self.backbone = nn.Sequential(*layers) if layers else nn.Identity()
        self.head = nn.Linear(width, 3)

    def forward(self, x):
        return self.head(self.backbone(x[:, -1]))


class PositionalEncoding(nn.Module):
    def __init__(self, width):
        super().__init__()
        pe = torch.zeros(500, width)
        position = torch.arange(500).unsqueeze(1).float()
        div_term = torch.exp(torch.arange(0, width, 2).float()
                             * (-torch.log(torch.tensor(10000.0)) / width))
        pe[:, 0::2] = torch.sin(position * div_term)
        pe[:, 1::2] = torch.cos(position * div_term)
        self.register_buffer('pe', pe.unsqueeze(0))

    def forward(self, x):
        return x + self.pe[:, :x.size(1)]


class TransformerModel(nn.Module):
    def __init__(self, width, hidden_size, nhead, num_layers):
        super().__init__()
        self.input_proj = nn.Linear(width, hidden_size)
        self.pos_encoder = PositionalEncoding(hidden_size)
        layer = nn.TransformerEncoderLayer(
            hidden_size, nhead, dim_feedforward=256, dropout=0.1,
            activation='relu', batch_first=True,
        )
        self.transformer_encoder = nn.TransformerEncoder(layer, num_layers=num_layers)
        self.head = nn.Sequential(
            nn.Linear(hidden_size, hidden_size), nn.ReLU(), nn.Linear(hidden_size, 3),
        )

    def forward(self, x):
        return self.head(self.transformer_encoder(self.pos_encoder(self.input_proj(x)))[:, -1])


class ForceModel(nn.Module):
    """Residual regressor with training normalization and an affine baseline."""

    def __init__(self, metadata):
        super().__init__()
        width = len(metadata['input_columns'])
        for key, size in (('input_mean', width), ('input_std', width),
                          ('target_mean', 3), ('target_std', 3)):
            self.register_buffer(key, torch.zeros(size))
        self.register_buffer('affine_weights', torch.zeros(width + 1, 3))

        config = metadata['model_config']
        kind = config['model_type']
        if kind == 'fcn':
            self.network = FCNModel(width, config['hidden_size'], config['num_layers'],
                                    config.get('dropout', 0.1))
        elif kind == 'transformer':
            self.network = TransformerModel(width, config['hidden_size'],
                                            config.get('nhead', 4), config['num_layers'])
        elif kind == 'ridge':
            self.network = None
        else:
            raise ValueError(f'Unsupported checkpoint model_type: {kind}')

    def forward(self, x):
        x = (x - self.input_mean) / self.input_std
        baseline = x[:, -1] @ self.affine_weights[:-1] + self.affine_weights[-1]
        residual = self.network(x) if self.network is not None else 0.0
        return (baseline + residual) * self.target_std + self.target_mean


class ForcePredictor:
    def __init__(self, checkpoint_path, expected_model):
        checkpoint = torch.load(checkpoint_path, map_location='cpu', weights_only=True)
        if checkpoint.get('format_version') != 1:
            raise ValueError('Expected a portable format-version-1 force checkpoint')
        self.metadata = metadata = checkpoint['metadata']
        declared_tools = metadata.get('tool_types') or metadata.get('tool_type') or []
        if isinstance(declared_tools, str):
            declared_tools = [declared_tools]
        if expected_model not in {model_id(value) for value in declared_tools}:
            raise ValueError(f'Checkpoint tool metadata {declared_tools!r} does not match {expected_model}')
        if metadata['target_frame'] != 'shaft' or metadata['target_units'] != 'N':
            raise ValueError('Expected a shaft-frame force checkpoint in newtons')
        target_columns = ('ati_fx', 'ati_fy', 'ati_fz')
        if tuple(metadata.get('target_columns', target_columns)) != target_columns:
            raise ValueError('Expected force outputs in x, y, z order')
        self.input_columns = tuple(metadata['input_columns'])
        if not self.input_columns or len(set(self.input_columns)) != len(self.input_columns):
            raise ValueError('Checkpoint input_columns must be nonempty and unique')
        self.sequence_length = metadata['sequence_length']
        self.sample_period_s = float(metadata['sample_period_s'])
        if not isinstance(self.sequence_length, int) or self.sequence_length < 1:
            raise ValueError('Checkpoint sequence_length must be a positive integer')
        if metadata['model_config']['model_type'] == 'transformer' and self.sequence_length > 500:
            raise ValueError('Transformer sequence length exceeds its positional encoding')
        if not np.isfinite(self.sample_period_s) or self.sample_period_s <= 0:
            raise ValueError('Checkpoint sample_period_s must be positive and finite')

        self.model = ForceModel(metadata)
        self.model.load_state_dict(checkpoint['state_dict'])
        self.model.eval()
        if (not all(torch.isfinite(value).all() for value in self.model.state_dict().values())
                or torch.any(self.model.input_std <= 0) or torch.any(self.model.target_std <= 0)):
            raise ValueError('Checkpoint has invalid model weights or normalization')

        self._constant_indices = np.empty(0, dtype=np.int64)
        self._constant_values = np.empty(0)
        if 'input_min' in metadata or 'input_max' in metadata:
            minimum = np.asarray(metadata.get('input_min'), dtype=np.float64)
            maximum = np.asarray(metadata.get('input_max'), dtype=np.float64)
            if (minimum.shape != (len(self.input_columns),) or maximum.shape != minimum.shape
                    or not np.isfinite(minimum).all() or not np.isfinite(maximum).all()
                    or np.any(minimum > maximum)):
                raise ValueError('Checkpoint feature bounds do not match input_columns')
            self._constant_indices = np.flatnonzero(minimum == maximum)
            self._constant_values = minimum[self._constant_indices]
        self._history = deque(maxlen=self.sequence_length)
        self._period_ns = round(self.sample_period_s * 1e9)
        self.reset()

    def reset(self):
        self._history.clear()
        self._last_input = None
        self._next_sample_ns = None
        self.prediction_stamp_ns = None
        self.window_gap_ns = None

    def _append_regular_samples(self, features, stamp_ns):
        """Interpolate short gaps using real samples on both sides of each grid point."""
        previous = self._last_input
        self._last_input = stamp_ns, features
        if previous is None or not 0 < stamp_ns - previous[0] <= self._period_ns * MAX_INTERPOLATION_PERIODS:
            self.window_gap_ns = None if previous is None else stamp_ns - previous[0]
            self._history.clear()
            self._history.append(features)
            self._next_sample_ns = stamp_ns + self._period_ns
            return stamp_ns

        previous_ns, previous_features = previous
        sample_ns = None
        while self._next_sample_ns <= stamp_ns + TIMESTAMP_ROUNDING_NS:
            sample_ns = self._next_sample_ns
            weight = min(1., (sample_ns - previous_ns) / (stamp_ns - previous_ns))
            self._history.append(previous_features + weight * (features - previous_features))
            self._next_sample_ns += self._period_ns
        return min(sample_ns, stamp_ns) if sample_ns is not None else None

    def add_sample(self, features, timestamp_s):
        """Advance the input window and report whether it has a new prediction point."""
        self.window_gap_ns = None
        features = np.asarray(features, dtype=np.float32)
        if features.shape != (len(self.input_columns),) or not np.isfinite(features).all():
            self.reset()
            raise ValueError(f'Expected {len(self.input_columns)} finite feature values')
        # Constant channels such as the raw torque placeholders have no trained
        # response and can be amplified by the normalization floor.
        if np.any(np.abs(features[self._constant_indices] - self._constant_values) > 1e-6):
            self.reset()
            raise ValueError('An input changed from its constant training value')
        if not np.isfinite(timestamp_s):
            self.reset()
            raise ValueError('Invalid inference timestamp')
        stamp_ns = round(timestamp_s * 1e9)
        if self.sequence_length == 1:
            self._history.append(features)
        else:
            stamp_ns = self._append_regular_samples(features.copy(), stamp_ns)
        if stamp_ns is None or len(self._history) < self.sequence_length:
            return False
        self.prediction_stamp_ns = stamp_ns
        return True

    @torch.inference_mode()
    def infer(self):
        """Evaluate the newest complete window."""
        x = torch.from_numpy(np.stack(self._history))[None]
        prediction = self.model(x)[0].numpy()
        if not np.isfinite(prediction).all():
            self.reset()
            raise RuntimeError('Model returned nonfinite force')
        return prediction

    def predict(self, features, timestamp_s):
        if self.add_sample(features, timestamp_s):
            return self.infer()
        return None
