"""Exact 14-state Mission Finite State Machine per docs/contracts/MISSION_FSM_AND_FAULTS.md."""
from __future__ import annotations

from datetime import datetime, timezone
from enum import Enum
from typing import Any


class MissionState(str, Enum):
    CREATED = "created"
    AWAITING_MANUAL_START = "awaiting_manual_start"
    PREPARING = "preparing"
    RUNNING = "running"
    PAUSED = "paused"
    WAITING_FOR_CLEAR_PATH = "waiting_for_clear_path"
    INTERVENTION_REQUIRED = "intervention_required"
    RETURNING_TO_CHARGE = "returning_to_charge"
    CHARGING = "charging"
    RESUMING_UNFINISHED = "resuming_unfinished"
    CANCELLED = "cancelled"
    COMPLETED_WITH_WARNINGS = "completed_with_warnings"
    COMPLETED_SUCCESS = "completed_success"
    COMPLETED_WITH_ERROR = "completed_with_error"


STATE_LABELS_RU: dict[str, str] = {
    MissionState.CREATED.value: "Создана",
    MissionState.AWAITING_MANUAL_START.value: "Ожидает ручного запуска",
    MissionState.PREPARING.value: "Подготовка",
    MissionState.RUNNING.value: "Выполняется",
    MissionState.PAUSED.value: "Приостановлена",
    MissionState.WAITING_FOR_CLEAR_PATH.value: "Ожидает освобождения пути",
    MissionState.INTERVENTION_REQUIRED.value: "Требуется вмешательство",
    MissionState.RETURNING_TO_CHARGE.value: "Возвращается на зарядку",
    MissionState.CHARGING.value: "Заряжается",
    MissionState.RESUMING_UNFINISHED.value: "Возобновляет незавершённую миссию",
    MissionState.CANCELLED.value: "Отменена",
    MissionState.COMPLETED_WITH_WARNINGS.value: "Завершена с замечаниями",
    MissionState.COMPLETED_SUCCESS.value: "Завершена успешно",
    MissionState.COMPLETED_WITH_ERROR.value: "Завершена с ошибкой",
}

ALL_STATES: tuple[str, ...] = tuple(s.value for s in MissionState)

TERMINAL_STATES: frozenset[str] = frozenset({
    MissionState.CANCELLED.value,
    MissionState.COMPLETED_WITH_WARNINGS.value,
    MissionState.COMPLETED_SUCCESS.value,
    MissionState.COMPLETED_WITH_ERROR.value,
})

ALLOWED_TRANSITIONS: dict[str, frozenset[str]] = {
    MissionState.CREATED.value: frozenset({
        MissionState.AWAITING_MANUAL_START.value,
        MissionState.PREPARING.value,
        MissionState.CANCELLED.value,
    }),
    MissionState.AWAITING_MANUAL_START.value: frozenset({
        MissionState.PREPARING.value,
        MissionState.CANCELLED.value,
    }),
    MissionState.PREPARING.value: frozenset({
        MissionState.RUNNING.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.CANCELLED.value,
        MissionState.COMPLETED_WITH_ERROR.value,
    }),
    MissionState.RUNNING.value: frozenset({
        MissionState.PAUSED.value,
        MissionState.WAITING_FOR_CLEAR_PATH.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.RETURNING_TO_CHARGE.value,
        MissionState.CANCELLED.value,
        MissionState.COMPLETED_SUCCESS.value,
        MissionState.COMPLETED_WITH_WARNINGS.value,
        MissionState.COMPLETED_WITH_ERROR.value,
    }),
    MissionState.PAUSED.value: frozenset({
        MissionState.RUNNING.value,
        MissionState.CANCELLED.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.RETURNING_TO_CHARGE.value,
    }),
    MissionState.WAITING_FOR_CLEAR_PATH.value: frozenset({
        MissionState.RUNNING.value,
        MissionState.PAUSED.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.CANCELLED.value,
        MissionState.RETURNING_TO_CHARGE.value,
    }),
    MissionState.INTERVENTION_REQUIRED.value: frozenset({
        MissionState.RUNNING.value,
        MissionState.PAUSED.value,
        MissionState.RETURNING_TO_CHARGE.value,
        MissionState.CANCELLED.value,
        MissionState.COMPLETED_WITH_ERROR.value,
    }),
    MissionState.RETURNING_TO_CHARGE.value: frozenset({
        MissionState.CHARGING.value,
        MissionState.PAUSED.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.CANCELLED.value,
        MissionState.COMPLETED_WITH_ERROR.value,
    }),
    MissionState.CHARGING.value: frozenset({
        MissionState.RESUMING_UNFINISHED.value,
        MissionState.COMPLETED_SUCCESS.value,
        MissionState.COMPLETED_WITH_WARNINGS.value,
        MissionState.CANCELLED.value,
        MissionState.INTERVENTION_REQUIRED.value,
    }),
    MissionState.RESUMING_UNFINISHED.value: frozenset({
        MissionState.RUNNING.value,
        MissionState.PAUSED.value,
        MissionState.INTERVENTION_REQUIRED.value,
        MissionState.CANCELLED.value,
        MissionState.COMPLETED_WITH_ERROR.value,
    }),
    MissionState.CANCELLED.value: frozenset(),
    MissionState.COMPLETED_WITH_WARNINGS.value: frozenset(),
    MissionState.COMPLETED_SUCCESS.value: frozenset(),
    MissionState.COMPLETED_WITH_ERROR.value: frozenset(),
}


class InvalidTransitionError(ValueError):
    """Raised when an illegal mission state transition is attempted."""

    def __init__(self, current_state: str, target_state: str, reason: str = "") -> None:
        self.current_state = current_state
        self.target_state = target_state
        msg = f"Illegal transition: {current_state!r} -> {target_state!r}"
        if reason:
            msg += f" ({reason})"
        super().__init__(msg)


def get_state_label_ru(state: str | MissionState) -> str:
    key = state.value if isinstance(state, MissionState) else str(state)
    return STATE_LABELS_RU.get(key, key)


def is_valid_transition(current: str | MissionState, target: str | MissionState) -> bool:
    cur = current.value if isinstance(current, MissionState) else str(current)
    nxt = target.value if isinstance(target, MissionState) else str(target)
    return nxt in ALLOWED_TRANSITIONS.get(cur, frozenset())


class MissionFSM:
    """Validated finite state machine tracking mission state and transition history."""

    def __init__(self, initial_state: str | MissionState = MissionState.CREATED) -> None:
        val = initial_state.value if isinstance(initial_state, MissionState) else str(initial_state)
        if val not in ALLOWED_TRANSITIONS:
            raise ValueError(f"Unknown mission state: {val!r}")
        self._state: str = val
        self.history: list[dict[str, Any]] = [
            {
                "from": None,
                "to": val,
                "reason": "init",
                "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
            }
        ]

    @property
    def state(self) -> str:
        return self._state

    @property
    def state_ru(self) -> str:
        return STATE_LABELS_RU[self._state]

    @property
    def is_terminal(self) -> bool:
        return self._state in TERMINAL_STATES

    def can_transition(self, target: str | MissionState) -> bool:
        return is_valid_transition(self._state, target)

    def transition(self, target: str | MissionState, reason: str = "") -> str:
        nxt = target.value if isinstance(target, MissionState) else str(target)
        if nxt not in ALLOWED_TRANSITIONS:
            raise InvalidTransitionError(self._state, nxt, "unknown state")
        if nxt not in ALLOWED_TRANSITIONS[self._state]:
            raise InvalidTransitionError(self._state, nxt, reason or "not allowed by transition table")
        prev = self._state
        self._state = nxt
        self.history.append({
            "from": prev,
            "to": nxt,
            "reason": reason,
            "ts": datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
        })
        return self._state
