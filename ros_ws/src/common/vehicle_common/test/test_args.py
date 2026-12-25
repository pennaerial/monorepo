from collections.abc import Callable, Mapping, Sequence
from datetime import datetime
from decimal import Decimal
from enum import Enum, Flag, IntEnum, IntFlag, StrEnum
from pathlib import Path
from typing import Annotated, Any, Literal, Optional, Union
from uuid import UUID

import pytest
from launch import LaunchContext
from pydantic import (
    BaseModel,
    DirectoryPath,
    Field,
    FilePath,
    FiniteFloat,
    NegativeFloat,
    NegativeInt,
    NewPath,
    NonNegativeFloat,
    NonNegativeInt,
    NonPositiveFloat,
    NonPositiveInt,
    PositiveFloat,
    PositiveInt,
    SocketPath,
    StrictStr,
    ValidationError,
    create_model,
)
from vehicle_common.launch_utils.args import Choices, LaunchModel, is_supported_type


def test_is_supported_type():
    class TestStrEnum(StrEnum):
        A = "a"
        B = "b"

    class TestIntEnum(IntEnum):
        A = 1
        B = 2

    class TestStringValueEnum(Enum):
        A = "a"
        B = "b"

    class TestIntegerValueEnum(Enum):
        A = 1
        B = 2

    class TestMixedEnum(Enum):
        A = "a"
        B = 1

    class TestFloatEnum(Enum):
        A = 1.5
        B = 2.5

    class TestBoolEnum(Enum):
        A = True
        B = False

    class TestEmptyEnum(Enum):
        pass

    class TestFlag(Flag):
        A = 1
        B = 2

    class TestIntFlag(IntFlag):
        A = 1
        B = 2

    class TestCustomClass:
        pass

    class TestPydanticModel(BaseModel):
        value: int

    test_cases = [
        # Scalars
        (str, True),
        (int, True),
        (float, True),
        (bool, True),
        (Path, True),
        (bytes, False),
        (complex, False),
        (Decimal, False),
        (object, False),
        (Any, False),
        (type(None), False),
        # Pydantic constrained types
        (PositiveInt, True),
        (NegativeInt, True),
        (NonNegativeInt, True),
        (NonPositiveInt, True),
        (PositiveFloat, True),
        (NegativeFloat, True),
        (NonNegativeFloat, True),
        (NonPositiveFloat, True),
        (FiniteFloat, True),
        (StrictStr, True),
        (FilePath, True),
        (DirectoryPath, True),
        (NewPath, True),
        (SocketPath, True),
        # Enums
        (TestStrEnum, True),
        (TestIntEnum, True),
        (TestStringValueEnum, True),
        (TestIntegerValueEnum, True),
        (TestMixedEnum, False),
        (TestFloatEnum, False),
        (TestBoolEnum, False),
        (TestEmptyEnum, False),
        (TestFlag, False),
        (TestIntFlag, False),
        # Literals
        (Literal["a", "b"], True),
        (Literal[1, 2, 3], True),
        (Literal["a"], True),
        (Literal["a", 1], False),
        (Literal[True, False], False),
        (Literal[1.5, 2.5], False),
        (Literal[None], False),
        # Lists
        (list[str], True),
        (list[int], True),
        (list[PositiveInt], True),
        (list[TestStrEnum], True),
        (list[Literal["a", "b"]], True),
        (list[Any], False),
        (list[bytes], False),
        (list, False),
        # Tuples
        (tuple[int], True),
        (tuple[int, float], True),
        (tuple[str, int, bool], True),
        (tuple[float, ...], True),
        (tuple[PositiveInt, PositiveInt], True),
        (tuple[int, bytes], False),
        (tuple[Any, ...], False),
        (tuple, False),
        # Dictionaries
        (dict[str, int], True),
        (dict[str, float], True),
        (dict[str, PositiveInt], True),
        (dict[str, TestIntEnum], True),
        (dict[int, str], False),
        (dict[float, int], False),
        (dict[str, Any], False),
        (dict[str, bytes], False),
        (dict, False),
        # Nested containers
        (list[list[int]], True),
        (list[tuple[float, float]], True),
        (dict[str, list[int]], True),
        (dict[str, tuple[int, ...]], True),
        (list[dict[str, PositiveInt]], True),
        (dict[str, list[tuple[float, float]]], True),
        (list[list[bytes]], False),
        (dict[str, list[Any]], False),
        (list[dict[int, str]], False),
        (tuple[int, list[set[str]]], False),
        # Annotated
        (Annotated[int, Field(gt=0)], True),
        (Annotated[str, Field(min_length=1)], True),
        (Annotated[list[int], Field(min_length=1)], True),
        (Annotated[bytes, Field()], False),
        (Annotated[list[Any], Field()], False),
        # Unions and nullable types
        (Optional[int], False),
        (int | None, False),
        (str | None, False),
        (int | float, False),
        (Union[int, str], False),
        (list[int | None], False),
        (dict[str, int | str], False),
        # Other unsupported types
        (set[int], False),
        (frozenset[str], False),
        (Sequence[int], False),
        (Mapping[str, int], False),
        (Callable, False),
        (datetime, False),
        (UUID, False),
        (TestCustomClass, False),
        (TestPydanticModel, False),
    ]

    for annotation, expected in test_cases:
        actual = is_supported_type(annotation)
        assert actual is expected, f"{annotation}: expected {expected}, got {actual}"


def test_launch_model():
    # Verify declarations, defaults, and supplied arguments round-trip through ROS.
    class TraceMode(IntEnum):
        OFF = 0
        ROS = 1

    class Priority(Enum):
        LOW = 1
        HIGH = 2

    class Args(LaunchModel):
        mission: str = Field(description="Mission name")
        count: PositiveInt = Field(default=4, description="Vehicle count")
        headless: bool = Field(default=False, description="Disable GUI")
        trace: TraceMode = Field(default=TraceMode.OFF, description="Tracing mode")
        priority: Priority = Field(default=Priority.HIGH, description="Priority")
        level: Literal[1, 2] = Field(default=1, description="Level")
        mode: Literal["auto", "manual"] = Field(default="auto", description="Mode")
        rate: Annotated[int, Choices(10, 20, 50)] = Field(default=10, description="Rate")
        poses: list[tuple[float, float]] = Field(
            default_factory=lambda: [(1.0, 2.0)], description="Spawn positions"
        )

    declarations = {arg.name: arg for arg in Args.declare_arguments()}

    # Check required arguments and generated descriptions.
    assert declarations["mission"].default_value is None
    assert declarations["headless"].description == "Disable GUI [choices: true, false]"
    assert declarations["trace"].description == "Tracing mode [choices: 0 (OFF), 1 (ROS)]"
    assert declarations["mode"].description == "Mode [choices: auto, manual]"
    assert declarations["rate"].description == "Rate [choices: 10, 20, 50]"

    # Simulate CLI overrides and let ROS populate the remaining defaults.
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "mission": "basic",
            "headless": "true",
            "trace": "1",
            "rate": "20",
            "unrelated": "ignored",
        }
    )
    for declaration in declarations.values():
        declaration.execute(context)

    args = Args.from_context(context)

    assert args.mission == "basic"
    assert args.count == 4
    assert args.headless is True
    assert args.trace is TraceMode.ROS
    assert args.priority is Priority.HIGH
    assert args.level == 1
    assert args.mode == "auto"
    assert args.rate == 20
    assert args.poses == [(1.0, 2.0)]
    assert not hasattr(args, "unrelated")


def test_invalid_launch_model():
    # Verify invalid launch argument definitions fail at class creation.
    class Mode(StrEnum):
        AUTO = "auto"
        MANUAL = "manual"

    test_cases = [
        # Missing or empty descriptions
        (str, None),
        (int, ""),
        (float, "   "),
        # Unsupported types
        (set[int], "Unsupported container"),
        (int | None, "Nullable argument"),
        # Conflicting choices
        (Annotated[bool, Choices(True)], "Boolean choices"),
        (Annotated[Mode, Choices("auto")], "Enum choices"),
        (Annotated[Literal["a", "b"], Choices("a")], "Literal choices"),
        (Annotated[list[int], Choices(1, 2)], "Container choices"),
        # Mismatched choice types
        (Annotated[int, Choices("1", "2")], "String choices for integer"),
        (Annotated[str, Choices(1, 2)], "Integer choices for string"),
        (Annotated[int, Choices(True)], "Boolean choice for integer"),
    ]

    for annotation, description in test_cases:
        with pytest.raises(TypeError, match="Launch argument"):
            create_model(
                "InvalidArgs",
                __base__=LaunchModel,
                value=(annotation, Field(description=description)),
            )

    with pytest.raises(ValueError, match="at least one value"):
        Choices()


def test_invalid_launch_arguments():
    # Verify malformed and invalid launch argument values are rejected at runtime.
    class Mode(StrEnum):
        AUTO = "auto"
        MANUAL = "manual"

    class Args(LaunchModel):
        count: PositiveInt = Field(description="Vehicle count")
        headless: bool = Field(default=False, description="Disable GUI")
        mode: Mode = Field(default=Mode.AUTO, description="Operating mode")
        axis: Literal["x", "y"] = Field(default="x", description="Axis")
        rate: Annotated[int, Choices(10, 20)] = Field(default=10, description="Rate")
        poses: list[tuple[float, float]] = Field(default_factory=list, description="Poses")

    test_cases = [
        ("count", "abc"),
        ("count", "0"),
        ("count", "-1"),
        ("headless", "maybe"),
        ("mode", "invalid"),
        ("axis", "z"),
        ("rate", "30"),
        ("poses", '[[1, "invalid"]]'),
        ("poses", "[[1, 2, 3]]"),
    ]

    # Missing required argument
    with pytest.raises(ValidationError, match="count"):
        Args.from_context(LaunchContext())

    for name, value in test_cases:
        context = LaunchContext()
        context.launch_configurations.update({"count": "1", name: value})
        with pytest.raises(ValidationError, match=name):
            Args.from_context(context)

    # Malformed JSON fails during deserialization before Pydantic validation.
    context = LaunchContext()
    context.launch_configurations.update({"count": "1", "poses": "[invalid"})
    with pytest.raises(ValueError, match="expected"):
        Args.from_context(context)


def test_invalid_defaults():
    # Verify invalid defaults fail during model validation or argument declaration.
    class InvalidDefaults(LaunchModel):
        count: PositiveInt = Field(default=-1, description="Vehicle count")
        rate: Annotated[int, Choices(10, 20)] = Field(default=30, description="Rate")

    with pytest.raises(ValidationError) as exc:
        InvalidDefaults()

    assert {error["loc"] for error in exc.value.errors()} == {("count",), ("rate",)}

    class NoneDefault(LaunchModel):
        value: str = Field(default=None, description="Invalid default")

    with pytest.raises(TypeError, match="cannot default to None"):
        NoneDefault.declare_arguments()

    class DependentDefault(LaunchModel):
        count: int = Field(default=4, description="Vehicle count")
        total: int = Field(default_factory=lambda data: data["count"], description="Total")

    with pytest.raises(TypeError, match="requires validated data"):
        DependentDefault.declare_arguments()
