"""Rover registry, id grammar and the prefix function (spec rover-identity, design D1, D3, D4)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from cc.rovers import (MISSING, RESERVED_IDS, RegistryError, Rover, RoverRegistry,
                       TargetError, check_rover_id, id_problem)

CC_DIR = Path(__file__).resolve().parents[1]
CONFIG = CC_DIR / "config" / "control_center.yaml"


def registry(*ids: str) -> RoverRegistry:
    return RoverRegistry.from_config({"rovers": [{"id": rover_id} for rover_id in ids]})


# ── Rover id grammar ─────────────────────────────────────────────────


@pytest.mark.parametrize("rover_id", ["xavier", "nano-2", "sim_1", "a", "0", "a" * 32, "arcanine"])
def test_valid_ids(rover_id):
    assert check_rover_id(rover_id) == rover_id
    assert id_problem(rover_id) is None


@pytest.mark.parametrize("rover_id", [
    "Xavier", "a/b", "a+b", "#", "-x", "", "a" * 33,
    "_x", "a b", "$sys", "x#", "é", "a\n", None, 7, ["a"]])
def test_invalid_ids_are_refused_naming_the_value(rover_id):
    with pytest.raises(RegistryError) as refused:
        check_rover_id(rover_id)
    assert repr(rover_id) in str(refused.value)


@pytest.mark.parametrize("rover_id", ["health", "alerts", "cmd"])
def test_reserved_words_are_refused(rover_id):
    assert rover_id in RESERVED_IDS
    with pytest.raises(RegistryError, match=f"'{rover_id}' is reserved"):
        check_rover_id(rover_id)


def test_the_grammar_is_the_one_of_design_d1():
    # The installer has its own copy (scripts/install_rover_control_center.sh);
    # this pins the Control Center's to the design's text.
    from cc.rovers import ROVER_ID_PATTERN
    assert ROVER_ID_PATTERN.pattern == r"^[a-z0-9][a-z0-9_-]{0,31}$"


# ── Rover registry ───────────────────────────────────────────────────


def test_without_a_rovers_key_one_anonymous_rover():
    reg = RoverRegistry.from_config({"mqtt": {}})
    assert not reg.multi
    assert reg.ids == []
    assert reg.rovers == [Rover(None)]
    assert RoverRegistry.from_config(None).rovers == [Rover(None)]
    assert RoverRegistry.from_config({}).rovers == [Rover(None)]


def test_listed_rovers_with_name_defaulting_to_the_id():
    reg = RoverRegistry.from_config({"rovers": [
        {"id": "arcanine", "name": "Arcanine"}, {"id": "bulbasaur"}]})
    assert reg.multi
    assert reg.ids == ["arcanine", "bulbasaur"]
    assert [(r.id, r.name) for r in reg.rovers] == [("arcanine", "Arcanine"), ("bulbasaur", "bulbasaur")]
    assert reg.name_of("arcanine") == "Arcanine"
    assert reg.get("c") is None


@pytest.mark.parametrize("rovers, names", [
    ([], ["rovers", "empty"]),
    (None, ["rovers", "empty"]),          # `rovers:` with every entry commented out
    ([{"id": "a"}, {"id": "a"}], ["rovers[1]", "'a'", "twice", "rovers[0]"]),
    ([{"id": "Bad Id"}], ["rovers[0]", "'Bad Id'"]),
    ([{"id": "health"}], ["rovers[0]", "'health'", "reserved"]),
    ([{"id": "a"}, {"name": "B"}], ["rovers[1]", "no id"]),
    ([{"id": "a"}, "b"], ["rovers[1]", "'b'"]),
    ([{"id": "a", "nmae": "A"}], ["rovers[0]", "nmae"]),
    ([{"id": "a", "name": ""}], ["rovers[0]", "'a'", "name"]),
    ([{"id": "a", "name": 5}], ["rovers[0]", "name"]),
    ({"id": "a"}, ["rovers", "list"]),
    ("a", ["rovers", "list"]),
])
def test_bad_registry_is_refused_naming_the_entry(rovers, names):
    with pytest.raises(RegistryError) as refused:
        RoverRegistry.from_config({"rovers": rovers})
    for name in names:
        assert name in str(refused.value)


def test_the_tracked_config_is_single_rover_mode():
    cfg = yaml.safe_load(CONFIG.read_text())
    assert "rovers" not in cfg
    assert not RoverRegistry.from_config(cfg).multi


def test_the_commented_example_in_the_tracked_config_is_a_valid_registry():
    # Uncommenting the example block (and nothing else) gives a working list.
    lines = CONFIG.read_text().splitlines()
    start = lines.index("# rovers:")
    block = []
    for line in lines[start:]:
        if not line.startswith("#"):
            break
        block.append(line[2:] if line.startswith("# ") else line[1:])
    reg = RoverRegistry.from_config(yaml.safe_load("\n".join(block)))
    assert [(r.id, r.name) for r in reg.rovers] == [("arcanine", "Arcanine"), ("bulbasaur", "bulbasaur")]


def test_the_tracked_config_keeps_one_mqtt_dashboard_and_influxdb_section():
    # scripts/install_rover_control_center.sh generates the rover's file from
    # this one by replacing a value in each of these sections.
    text = CONFIG.read_text()
    for section in ("mqtt", "dashboard", "influxdb"):
        assert len(re.findall(rf"^{section}:", text, flags=re.M)) == 1


# ── Prefix function ──────────────────────────────────────────────────


def test_prefix_on_and_off():
    a = Rover("a")
    assert a.topic("rover/health/overall") == "rover/a/health/overall"
    assert a.own("rover/a/health/overall") == "rover/health/overall"
    assert a.topic("rover/cmd/arm") == "rover/a/cmd/arm"
    assert a.own(a.topic("rover/cmd/ack")) == "rover/cmd/ack"
    assert a.topic("rover/health/#") == "rover/a/health/#"


def test_a_topic_of_another_id_or_of_no_id_is_not_mine():
    a = Rover("a")
    assert a.own("rover/b/health/overall") is None
    assert a.own("rover/health/overall") is None
    assert a.own("rover/ab/health/overall") is None
    assert a.own("rover/a") is None
    assert a.own("other/a/health/overall") is None


def test_the_anonymous_rover_is_the_identity():
    anonymous = Rover(None)
    assert anonymous.prefix == "rover/"
    for topic in ("rover/health/overall", "rover/cmd/arm", "test/net"):
        assert anonymous.topic(topic) == topic
        assert anonymous.own(topic) == topic


def test_a_topic_outside_rover_cannot_carry_an_id():
    with pytest.raises(ValueError, match="test/net"):
        Rover("a").topic("test/net")


def test_route_through_the_registry():
    reg = registry("a", "b")
    assert reg.route("rover/a/health/overall") == ("a", "rover/health/overall")
    assert reg.route("rover/b/cmd/ack") == ("b", "rover/cmd/ack")
    assert reg.route("rover/c/health/overall") is None     # unlisted
    assert reg.route("rover/health/overall") is None       # no id
    assert reg.route("rover/alerts") is None
    assert reg.route("elsewhere/a/x") is None
    assert RoverRegistry.single().route("rover/health/overall") == (None, "rover/health/overall")


# ── The target of a command and of a request ─────────────────────────


def test_command_target_in_multi_rover_mode():
    reg = registry("a", "b")
    assert reg.command_target("a") == "a"
    for value in (MISSING, None):
        with pytest.raises(TargetError, match="Name a rover"):
            reg.command_target(value)
    with pytest.raises(TargetError, match="'c' is not listed"):
        reg.command_target("c")
    for value in (["a", "b"], ["a"], ("a",), {"a"}, {"id": "a"}, 1, True):
        with pytest.raises(TargetError, match="exactly one rover"):
            reg.command_target(value)
    with pytest.raises(TargetError, match="not listed"):
        reg.command_target("")
    with pytest.raises(TargetError, match="not listed"):
        reg.command_target("all")


def test_command_target_in_single_rover_mode():
    reg = RoverRegistry.single()
    assert reg.command_target() is None
    assert reg.command_target(MISSING) is None
    for value in ("a", None, ["a"], ""):
        with pytest.raises(TargetError, match="no rovers list"):
            reg.command_target(value)


def test_request_target():
    reg = registry("a", "b")
    assert reg.request_target(["b"]) == "b"
    for values in ([], ["c"], ["a", "b"], ["a", "a"], [""]):
        with pytest.raises(TargetError):
            reg.request_target(values)
    single = RoverRegistry.single()
    assert single.request_target([]) is None
    with pytest.raises(TargetError, match="no rovers list"):
        single.request_target(["a"])


# ── main.py: a bad registry stops the start ──────────────────────────


@pytest.mark.parametrize("rovers, named", [
    ("[]", "empty"),
    ("[{id: a}, {id: a}]", "rovers[1]: id 'a' is listed twice"),
    ('[{id: "Bad Id"}]', "rovers[0]: 'Bad Id'"),
])
def test_main_exits_at_start_naming_the_entry(tmp_path, rovers, named):
    # Exits while it builds the components, before any connection is made.
    # Should that ever change, the addresses below reach nothing that listens.
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg["mqtt"].update(broker_host="127.0.0.1", broker_port=1)
    cfg["influxdb"]["url"] = "http://127.0.0.1:1"
    cfg["dashboard"]["port"] = 0
    config = tmp_path / "cc.yaml"
    config.write_text(yaml.safe_dump(cfg) + f"\nrovers: {rovers}\n")
    result = subprocess.run([sys.executable, "main.py", str(config)], cwd=CC_DIR,
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 2
    assert named in result.stderr


def test_main_builds_every_component_with_the_registry():
    import main
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg["rovers"] = [{"id": "a"}, {"id": "b", "name": "Bee"}]
    parts = main.build_components(cfg)
    assert parts["registry"].ids == ["a", "b"]
    for name in ("mqtt_rx", "notifier", "safety", "gateway", "dashboard"):
        assert parts[name]._registry is parts["registry"]
    assert not main.build_components(yaml.safe_load(CONFIG.read_text()))["registry"].multi


def test_main_refuses_a_command_topic_that_cannot_carry_an_id():
    import main
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg["rovers"] = [{"id": "a"}]
    cfg["cmd_gateway"]["topics"]["network"] = "test/net"
    with pytest.raises(ValueError, match="test/net"):
        main.build_components(cfg)
