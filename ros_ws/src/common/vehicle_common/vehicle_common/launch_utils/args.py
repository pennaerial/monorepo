from dataclasses import dataclass
from enum import Enum, Flag, IntEnum, StrEnum
from pathlib import Path
from textwrap import fill
from typing import Annotated, Any, Generic, Literal, Self, TypeVar, get_args, get_origin

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from pydantic import BaseModel, ConfigDict, ValidationInfo, field_validator
from pydantic.fields import FieldInfo
from pydantic_core import from_json, to_json

SUPPORTED_SCALARS = frozenset(
    {
        str,
        int,
        float,
        bool,
        Path,
    }
)

SUPPORTED_ENUMS = frozenset(
    {
        StrEnum,
        IntEnum,
    }
)

SUPPORTED_ENUM_VALUE_TYPES = frozenset(
    {
        str,
        int,
    }
)

SUPPORTED_CONTAINERS = frozenset(
    {
        list,
        tuple,
        dict,
    }
)

SUPPORTED_MODIFIERS = frozenset(
    {
        Annotated,
        Literal,
    }
)


T = TypeVar("T")


@dataclass(frozen=True)
class Choices(Generic[T]):
    """Explicit choices for a launch argument."""

    values: tuple[T, ...]

    def __init__(self, *values: T) -> None:
        if not values:
            raise ValueError("Choices requires at least one value.")
        object.__setattr__(self, "values", values)


def _get_choices(field: FieldInfo) -> Choices[Any] | None:
    """Extract custom choices from Pydantic field metadata."""
    return next((m for m in field.metadata if isinstance(m, Choices)), None)


def is_supported_type(annotation: Any) -> bool:
    """Recursively check whether a launch argument type is supported."""
    origin = get_origin(annotation)
    args = get_args(annotation)

    # Scalars
    if annotation in SUPPORTED_SCALARS:
        return True

    # Enums
    if isinstance(annotation, type) and issubclass(annotation, Enum):
        if issubclass(annotation, Flag) or not len(annotation):
            return False

        if issubclass(annotation, tuple(SUPPORTED_ENUMS)):
            return True

        value_types = {type(member.value) for member in annotation}
        return len(value_types) == 1 and value_types <= SUPPORTED_ENUM_VALUE_TYPES

    # Modifiers
    if origin in SUPPORTED_MODIFIERS:
        if origin is Annotated:
            # Pydantic constrained types wrap their underlying type in Annotated.
            return is_supported_type(args[0])

        if origin is Literal:
            value_types = {type(value) for value in args}
            return len(value_types) == 1 and value_types <= SUPPORTED_ENUM_VALUE_TYPES

    # Containers
    if origin in SUPPORTED_CONTAINERS:
        if not args:
            return False

        if origin is dict:
            return len(args) == 2 and args[0] is str and is_supported_type(args[1])

        if origin is tuple and len(args) == 2 and args[1] is Ellipsis:
            return is_supported_type(args[0])

        return all(is_supported_type(arg) for arg in args)

    return False


def _serialize(value: Any) -> str:
    """Serialize a supported Python value into a ROS launch argument string."""
    if isinstance(value, Enum):
        return str(value.value)

    if isinstance(value, bool):
        return "true" if value else "false"

    if isinstance(value, (list, tuple, dict)):
        return to_json(value).decode()

    return str(value)


def _deserialize(value: str, annotation: Any) -> Any:
    """Deserialize a ROS launch argument string for Pydantic validation."""
    origin = get_origin(annotation)
    args = get_args(annotation)

    if origin is Annotated:
        return _deserialize(value, args[0])

    # Containers are encoded as JSON in ROS launch arguments.
    if origin in SUPPORTED_CONTAINERS:
        return from_json(value)

    # Integer literals and enums require explicit conversion before validation.
    if origin is Literal and type(args[0]) is int:
        return int(value)

    if isinstance(annotation, type) and issubclass(annotation, Enum):
        if type(next(iter(annotation)).value) is int:
            return int(value)

    return value


def _format_description(field: FieldInfo) -> str:
    """Append supported choices to a launch argument description."""
    assert field.description is not None
    description = field.description
    annotation = field.annotation
    custom_choices = _get_choices(field)

    if custom_choices is not None:
        choices = [_serialize(value) for value in custom_choices.values]
    elif annotation is bool:
        choices = ["true", "false"]
    elif get_origin(annotation) is Literal:
        choices = [_serialize(value) for value in get_args(annotation)]
    elif isinstance(annotation, type) and issubclass(annotation, Enum):
        choices = [f"{member.value} ({member.name})" for member in annotation]
    else:
        return description

    # ROS --show-args indents descriptions by eight spaces.
    indent = " " * 8
    return fill(
        f"{description} [choices: {', '.join(choices)}]",
        width=120,
        initial_indent=indent,
        subsequent_indent=indent,
        break_long_words=False,
        break_on_hyphens=False,
    ).removeprefix(indent)


class LaunchModel(BaseModel):
    model_config = ConfigDict(validate_default=True)

    def __str__(self) -> str:
        """Format launch arguments with aligned values for logging."""
        fields = type(self).model_fields
        width = max(map(len, fields), default=0)
        return "\n".join(
            f"  {name:<{width}} : {_serialize(getattr(self, name))}" for name in fields
        )

    @field_validator("*", mode="after")
    @classmethod
    def validate_choices(cls, value: Any, info: ValidationInfo) -> Any:
        """Validate custom choices after Pydantic type conversion."""
        assert info.field_name is not None
        choices = _get_choices(cls.model_fields[info.field_name])

        if choices is not None and value not in choices.values:
            raise ValueError(f"Expected one of {choices.values}")

        return value

    # enforce field descriptions and supported launch argument types
    @classmethod
    def __pydantic_init_subclass__(cls, **kwargs: Any) -> None:
        super().__pydantic_init_subclass__(**kwargs)

        for name, field in cls.model_fields.items():
            if not field.description or not field.description.strip():
                raise TypeError(
                    f"Launch argument '{cls.__name__}.{name}' requires a non-empty description. "
                    'Use Pydantic\'s Field(description="...") to provide one.'
                )

            if not is_supported_type(field.annotation):
                raise TypeError(
                    f"Launch argument '{cls.__name__}.{name}' has unsupported "
                    f"type '{field.annotation}'."
                )

            choices = _get_choices(field)
            if choices is not None:
                annotation = field.annotation

                # don't allow use of Choices when type annotation is not scalar or is bool
                # Bool, Enum, and Literal already have inferred choices.
                if annotation not in SUPPORTED_SCALARS or annotation is bool:
                    raise TypeError(
                        f"Launch argument '{cls.__name__}.{name}' cannot use "
                        f"Choices with type '{annotation}'."
                    )

                # validate that all choices values are of valid type
                for value in choices.values:
                    if isinstance(value, (bool, Enum)) or not isinstance(value, annotation):
                        raise TypeError(
                            f"Launch argument '{cls.__name__}.{name}' has invalid "
                            f"choice {value!r}. Expected '{annotation.__name__}'."
                        )

    @classmethod
    def declare_arguments(cls) -> list[DeclareLaunchArgument]:
        """Generate ROS launch argument declarations from model fields."""
        launch_args = []

        for name, field in cls.model_fields.items():
            default_value = None
            if not field.is_required():
                if field.default_factory_takes_validated_data:
                    raise TypeError(
                        f"Launch argument '{cls.__name__}.{name}' cannot use "
                        "a default factory that requires validated data."
                    )
                default = field.get_default(call_default_factory=True)
                if default is None:
                    raise TypeError(
                        f"Launch argument '{cls.__name__}.{name}' cannot default to None."
                    )
                default_value = _serialize(default)

            launch_args.append(
                DeclareLaunchArgument(
                    name,
                    default_value=default_value,
                    description=_format_description(field),
                )
            )

        return launch_args

    @classmethod
    def from_context(cls, context: LaunchContext) -> Self:
        """Deserialize and validate launch arguments from the ROS launch context."""
        config = context.launch_configurations
        values = {
            name: _deserialize(config[name], field.annotation)
            for name, field in cls.model_fields.items()
            if name in config
        }

        return cls.model_validate(values)
