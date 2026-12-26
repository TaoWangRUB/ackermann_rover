"""The rovers this Control Center knows, and their topics (design D1, D3, D4).

Without a `rovers` list in the configuration the registry holds one rover
without an id: its topics are today's (`rover/health/overall`, `rover/cmd/arm`)
and nothing anywhere carries a `rover` key. With a list, each rover `x` is
addressed as `rover/x/<suffix>` on the shared broker, where the bridge of the
rover's own broker adds and removes the `x/`.

Everything else in the Control Center is written once for "a rover": the
single-rover case is the registry with its one anonymous rover.
"""
import re
from dataclasses import dataclass
from typing import Any

TOPIC_ROOT = "rover/"

# 1 to 32 characters, lower case, digits, '_' and '-', not starting with '_'
# or '-'. This keeps MQTT wildcards ('+', '#'), '/', '$' and upper case out of
# topics and of the bridge's client id. The length has to have a limit; 32 is
# generous for names like `arcanine` and has no further derivation.
ROVER_ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9_-]{0,31}$")

# Topics of a rover without an id start with these words: `rover/health/...`
# must never read as "rover `health`, topic `...`".
RESERVED_IDS = ("health", "alerts", "cmd")


class RegistryError(ValueError):
    """The `rovers` list cannot be used; the message names the entry."""


class TargetError(ValueError):
    """A request or command does not name exactly one rover this Control Center knows."""


class _Missing:
    def __repr__(self) -> str:
        return "MISSING"


# A command or request that does not carry a `rover` at all (as opposed to one
# that carries a `rover` of None, an empty string or a list).
MISSING: Any = _Missing()


def id_problem(value: Any) -> str | None:
    """Why `value` is not a rover id, or None when it is one."""
    if not isinstance(value, str):
        return f"a rover id is a string, got {value!r}"
    if value in RESERVED_IDS:
        return (f"{value!r} is reserved: rover/{value}/... is a topic of a rover "
                f"without an id ({', '.join(RESERVED_IDS)} cannot be ids)")
    # fullmatch: with match(), '$' would also accept an id followed by a newline.
    if not ROVER_ID_PATTERN.fullmatch(value):
        return (f"{value!r} is not a rover id: 1 to 32 characters of a-z, 0-9, '_' "
                f"and '-', starting with a letter or digit")
    return None


def check_rover_id(value: Any) -> str:
    """Return `value` when it is a rover id; raise RegistryError naming it otherwise."""
    problem = id_problem(value)
    if problem:
        raise RegistryError(problem)
    return value


@dataclass(frozen=True)
class Rover:
    """One rover: an id (None for the single anonymous rover) and a name for the page."""

    id: str | None
    name: str | None = None

    @property
    def prefix(self) -> str:
        return TOPIC_ROOT if self.id is None else f"{TOPIC_ROOT}{self.id}/"

    def topic(self, legacy_topic: str) -> str:
        """The topic on which this rover is addressed: the id goes after `rover/`.

        The anonymous rover's topic is the legacy topic itself. A topic that
        does not start with `rover/` cannot carry an id and is an error for a
        rover with one.
        """
        if self.id is None:
            return legacy_topic
        if not legacy_topic.startswith(TOPIC_ROOT):
            raise ValueError(
                f"topic {legacy_topic!r} does not start with {TOPIC_ROOT!r}, so rover "
                f"{self.id!r} cannot be addressed on it")
        return self.prefix + legacy_topic[len(TOPIC_ROOT):]

    def own(self, topic: str) -> str | None:
        """The legacy topic, when `topic` is this rover's; None ("not mine") otherwise."""
        if self.id is None:
            return topic
        if not topic.startswith(self.prefix):
            return None
        return TOPIC_ROOT + topic[len(self.prefix):]


class RoverRegistry:
    """The rovers of this Control Center, from the configuration's `rovers` list."""

    def __init__(self, rovers: list[Rover]) -> None:
        if not rovers:
            raise RegistryError("a registry holds at least one rover")
        anonymous = [rover for rover in rovers if rover.id is None]
        if anonymous and len(rovers) > 1:
            raise RegistryError("a rover without an id is only possible alone")
        self._rovers = list(rovers)
        self._by_id = {rover.id: rover for rover in rovers}

    @classmethod
    def single(cls) -> "RoverRegistry":
        """Single-rover mode: one rover without an id, exactly today's Control Center."""
        return cls([Rover(None)])

    @classmethod
    def from_config(cls, cfg: dict[str, Any] | None) -> "RoverRegistry":
        """The registry from the whole configuration.

        No `rovers` key is single-rover mode. A `rovers` key that lists no
        rover (`[]`, or `rovers:` with every entry commented out) is an error,
        not single-rover mode: falling back would silently change what the
        page does because of a typo.
        """
        if not cfg or "rovers" not in cfg:
            return cls.single()
        entries = cfg["rovers"]
        if entries is None or (isinstance(entries, list) and not entries):
            raise RegistryError("rovers: the list is empty; list at least one rover, "
                                "or remove the key for single-rover mode")
        if not isinstance(entries, list):
            raise RegistryError(f"rovers: expected a list of rovers, got {entries!r}")

        rovers: list[Rover] = []
        seen: dict[str, int] = {}
        for index, entry in enumerate(entries):
            where = f"rovers[{index}]"
            if not isinstance(entry, dict):
                raise RegistryError(f"{where}: expected a mapping with an id, got {entry!r}")
            unknown = sorted(str(key) for key in entry if key not in ("id", "name"))
            if unknown:
                raise RegistryError(f"{where} ({entry!r}): unknown key(s) {', '.join(unknown)}; "
                                    f"an entry has an id and optionally a name")
            if "id" not in entry:
                raise RegistryError(f"{where} ({entry!r}): no id")
            rover_id = entry["id"]
            problem = id_problem(rover_id)
            if problem:
                raise RegistryError(f"{where}: {problem}")
            if rover_id in seen:
                raise RegistryError(f"{where}: id {rover_id!r} is listed twice "
                                    f"(also rovers[{seen[rover_id]}])")
            seen[rover_id] = index
            name = entry.get("name", rover_id)
            if not isinstance(name, str) or not name.strip():
                raise RegistryError(f"{where} (id {rover_id!r}): name must be a non-empty "
                                    f"string, got {name!r}")
            rovers.append(Rover(rover_id, name.strip()))
        return cls(rovers)

    @property
    def multi(self) -> bool:
        return self._rovers[0].id is not None

    @property
    def rovers(self) -> list[Rover]:
        return list(self._rovers)

    @property
    def ids(self) -> list[str]:
        """The listed ids; empty in single-rover mode."""
        return [rover.id for rover in self._rovers if rover.id is not None]

    def get(self, rover_id: str | None) -> Rover | None:
        return self._by_id.get(rover_id)

    def name_of(self, rover_id: str | None) -> str | None:
        rover = self._by_id.get(rover_id)
        return rover.name if rover is not None else None

    def topic(self, legacy_topic: str, rover_id: str | None) -> str:
        """The topic of a listed rover (the legacy topic for the anonymous rover)."""
        rover = self._by_id.get(rover_id)
        if rover is None:
            raise TargetError(f"rover {rover_id!r} is not listed")
        return rover.topic(legacy_topic)

    def route(self, topic: str) -> tuple[str | None, str] | None:
        """(rover id, legacy topic) for a topic of a listed rover; None for any other.

        The id cannot contain '/', so the segment after `rover/` is the id.
        """
        if not self.multi:
            return None, topic
        if not topic.startswith(TOPIC_ROOT):
            return None
        rover_id = topic[len(TOPIC_ROOT):].split("/", 1)[0]
        rover = self._by_id.get(rover_id)
        if rover is None:
            return None
        legacy = rover.own(topic)
        return (rover_id, legacy) if legacy is not None else None

    def command_target(self, value: Any = MISSING) -> str | None:
        """The rover a command goes to, from the command's `rover`.

        Multi-rover mode: exactly one listed id, as a string; there is no
        default and no "all". Single-rover mode: no `rover` at all, so that a
        page built for several rovers cannot drive the one rover of a Control
        Center that does not know about ids.
        """
        if not self.multi:
            if value is MISSING:
                return None
            raise TargetError(f"This Control Center has no rovers list: a command must not "
                              f"name a rover (got rover={value!r})")
        listed = ", ".join(self.ids)
        if value is MISSING or value is None:
            raise TargetError(f"Name a rover: a command needs 'rover' set to one of {listed}")
        if not isinstance(value, str):
            raise TargetError(f"A command names exactly one rover by its id, got "
                              f"rover={value!r}; listed: {listed}")
        if value not in self._by_id:
            raise TargetError(f"Rover {value!r} is not listed; listed: {listed}")
        return value

    def request_target(self, values: list[str]) -> str | None:
        """The rover of a REST or WebSocket request, from its `rover` query values."""
        if not self.multi:
            if not values:
                return None
            raise TargetError("This Control Center has no rovers list: leave out the rover "
                              "parameter")
        if len(values) != 1:
            raise TargetError("Name one rover: rover=<id>" if not values
                              else "Name one rover only, not several")
        value = values[0]
        if value not in self._by_id:
            raise TargetError(f"Rover {value!r} is not listed")
        return value
