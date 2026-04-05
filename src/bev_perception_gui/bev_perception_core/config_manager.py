"""
Configuration Manager - Loads and manages GUI configuration.
"""

from pathlib import Path
from typing import Any, Dict, Optional
import yaml


class BevPerceptionConfig:
    """Configuration manager for BEV perception GUI."""

    def __init__(self, config_path: Optional[str] = None):
        self.config = self._load_default_config()
        self._theme_cache = None
        if config_path:
            self._load_from_file(config_path)

    def _load_default_config(self) -> Dict[str, Any]:
        """Load default configuration."""
        return {
            'bev_view': {
                'x_range': [-50, 50],
                'y_range': [-50, 50],
                'resolution': 0.1,
                'show_grid': True,
                'show_ego_vehicle': True
            },
            'detection': {
                'show_labels': True,
                'show_confidence': True,
                'show_velocity': True,
                'color_by_class': True
            },
            'sensors': {
                'show_lidar': True,
                'show_radar': True,
                'show_cameras': ['front']
            },
            'theme': 'dark',
            'window': {
                'geometry': None,
                'splitter_sizes': None
            }
        }

    def _load_from_file(self, config_path: str):
        """Load configuration from YAML file."""
        path = Path(config_path)
        if path.exists():
            with open(path, 'r') as f:
                file_config = yaml.safe_load(f)
                self._deep_update(self.config, file_config)

    def _deep_update(self, base: Dict, update: Dict):
        """Deep update a dictionary."""
        for key, value in update.items():
            if isinstance(value, dict) and key in base and isinstance(base[key], dict):
                self._deep_update(base[key], value)
            else:
                base[key] = value

    def load_theme(self, theme_path: str) -> Dict[str, Any]:
        """Load theme configuration."""
        path = Path(theme_path)
        if path.exists():
            with open(path, 'r') as f:
                self._theme_cache = yaml.safe_load(f)
                return self._theme_cache
        return {}

    def save(self, config_path: str):
        """Save configuration to YAML file."""
        path = Path(config_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, 'w') as f:
            yaml.dump(self.config, f, default_flow_style=False)

    def get(self, key: str, default: Any = None) -> Any:
        """Get a configuration value by dot-separated key."""
        keys = key.split('.')
        value = self.config
        for k in keys:
            if isinstance(value, dict) and k in value:
                value = value[k]
            else:
                return default
        return value

    def set(self, key: str, value: Any):
        """Set a configuration value by dot-separated key."""
        keys = key.split('.')
        config = self.config
        for k in keys[:-1]:
            if k not in config:
                config[k] = {}
            config = config[k]
        config[keys[-1]] = value
