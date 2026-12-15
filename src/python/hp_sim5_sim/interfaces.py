"""Serializable contracts for hp-sim5 experiments and persistent artifact stores."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Mapping, Protocol, Sequence, runtime_checkable
import uuid


@dataclass
class ExperimentSpec:
    """Portable, JSON-serializable specification of one headless experiment."""

    kind: str  # 'autocal', 'sweep_collection', 'command'
    machine: str = "hangprinter_3"
    experiment_id: str = field(default_factory=lambda: uuid.uuid4().hex[:16])
    args: list[str] = field(default_factory=list)
    collector_args: list[str] = field(default_factory=list)
    command: list[str] = field(default_factory=list)
    recording_mode: str = "none"
    solver: str = "native"  # 'native' or 'wasm'
    timeout_s: float = 3600.0
    max_physics_steps: int | None = None
    threads: int = 1
    env: dict[str, str] = field(default_factory=dict)
    tags: list[str] = field(default_factory=list)
    metadata: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ExperimentSpec":
        allowed = set(cls.__dataclass_fields__)
        unknown = set(data) - allowed
        if unknown:
            raise ValueError(f"Unknown ExperimentSpec fields: {sorted(unknown)}")
        return cls(**dict(data))


@dataclass
class ExperimentResult:
    """Portable result returned by local or Colab experiment runners."""

    experiment_id: str
    kind: str
    status: str  # 'ok', 'failed', 'timeout', 'cancelled'
    exit_code: int
    backend: str
    wall_s: float
    simulated_s: float | None = None
    total_steps: int | None = None
    metrics: dict[str, Any] = field(default_factory=dict)
    scratch_dir: str | None = None
    artifact_uri: str | None = None
    manifest: dict[str, Any] = field(default_factory=dict)
    error: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "ExperimentResult":
        allowed = set(cls.__dataclass_fields__)
        filtered = {k: v for k, v in data.items() if k in allowed}
        return cls(**filtered)


@dataclass(frozen=True)
class ArtifactRecord:
    """Verified metadata for one stored artifact file."""

    experiment_id: str
    rel_path: str
    size_bytes: int
    sha256: str
    uri: str
    remote_id: str | None = None
    content_type: str = "application/octet-stream"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@runtime_checkable
class ArtifactStore(Protocol):
    """Persistent storage for large experiment artifacts (local or Google Drive)."""

    @property
    def uri(self) -> str: ...

    def put_file(
        self,
        experiment_id: str,
        rel_path: str,
        local_path: Path,
        *,
        metadata: Mapping[str, Any] | None = None,
    ) -> ArtifactRecord: ...

    def put_directory(
        self,
        experiment_id: str,
        local_dir: Path,
        *,
        metadata: Mapping[str, Any] | None = None,
        exclude_globs: Sequence[str] = (),
    ) -> dict[str, Any]: ...

    def get_file(self, experiment_id: str, rel_path: str, dest_path: Path) -> Path: ...

    def get_experiment(
        self,
        experiment_id: str,
        dest_dir: Path,
        *,
        rel_paths: Sequence[str] | None = None,
    ) -> Path: ...

    def get_manifest(self, experiment_id: str) -> dict[str, Any]: ...

    def list_experiments(
        self,
        *,
        tags: Sequence[str] = (),
        kind: str | None = None,
        limit: int | None = 100,
    ) -> list[dict[str, Any]]: ...

    def exists(self, experiment_id: str, rel_path: str | None = None) -> bool: ...
