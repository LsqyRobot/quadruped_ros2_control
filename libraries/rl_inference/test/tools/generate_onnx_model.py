#!/usr/bin/env python3
"""Generate the tiny ONNX models used by the rl_inference ONNX smoke tests.

The models are built with the raw protobuf wire format so that neither the
`onnx` Python package nor any download is required.

add_bias.onnx:
    input  x : float32[1, 3]
    const  bias  = [0.5, -1.0, 2.0]   (shape [3])
    const  scale = [2.0,  3.0, 4.0]   (shape [3])
    output y = x + bias : float32[1, 3]
    output z = x * scale : float32[1, 3]

sub.onnx:
    input  x : float32[1, 3]
    input  w : float32[1, 3]
    output y = x - w : float32[1, 3]

Usage (from anywhere):
    python3 generate_onnx_model.py [models_dir]
"""

import os
import struct
import sys


def varint(value: int) -> bytes:
    if value < 0:
        value += 1 << 64
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        if value:
            out.append(byte | 0x80)
        else:
            out.append(byte)
            return bytes(out)


def key(field: int, wire_type: int) -> bytes:
    return varint((field << 3) | wire_type)


def field_varint(field: int, value: int) -> bytes:
    return key(field, 0) + varint(value)


def field_bytes(field: int, data: bytes) -> bytes:
    return key(field, 2) + varint(len(data)) + data


def field_str(field: int, text: str) -> bytes:
    return field_bytes(field, text.encode("utf-8"))


def value_info(name: str, dims) -> bytes:
    shape = b"".join(field_bytes(1, field_varint(1, dim)) for dim in dims)
    tensor_type = field_varint(1, 1) + field_bytes(2, shape)  # elem_type=FLOAT, shape
    type_proto = field_bytes(1, tensor_type)  # TypeProto.tensor_type
    return field_str(1, name) + field_bytes(2, type_proto)


def tensor_proto(name: str, dims, values) -> bytes:
    raw = struct.pack("<%df" % len(values), *values)
    return (
        b"".join(field_varint(1, dim) for dim in dims)
        + field_varint(2, 1)  # FLOAT
        + field_str(8, name)
        + field_bytes(9, raw)
    )


def node_proto(op_type: str, inputs, outputs, name: str) -> bytes:
    return (
        b"".join(field_str(1, item) for item in inputs)
        + b"".join(field_str(2, item) for item in outputs)
        + field_str(3, name)
        + field_str(4, op_type)
    )


def wrap_model(graph_name: str, body: bytes) -> bytes:
    graph = field_str(2, graph_name) + body
    opset = field_varint(2, 17)  # OperatorSetIdProto: default domain, version 17
    return (
        field_varint(1, 8)  # ir_version
        + field_str(2, "rl_inference")
        + field_str(3, "1.0")
        + field_bytes(7, graph)
        + field_bytes(8, opset)
    )


def build_add_model() -> bytes:
    body = (
        field_bytes(1, node_proto("Add", ["x", "bias"], ["y"], "add_bias"))
        + field_bytes(1, node_proto("Mul", ["x", "scale"], ["z"], "mul_scale"))
        + field_bytes(5, tensor_proto("bias", [3], [0.5, -1.0, 2.0]))
        + field_bytes(5, tensor_proto("scale", [3], [2.0, 3.0, 4.0]))
        + field_bytes(11, value_info("x", [1, 3]))
        + field_bytes(12, value_info("y", [1, 3]))
        + field_bytes(12, value_info("z", [1, 3]))
    )
    return wrap_model("rl_inference_add_bias", body)


def build_sub_model() -> bytes:
    body = (
        field_bytes(1, node_proto("Sub", ["x", "w"], ["y"], "sub_inputs"))
        + field_bytes(11, value_info("x", [1, 3]))
        + field_bytes(11, value_info("w", [1, 3]))
        + field_bytes(12, value_info("y", [1, 3]))
    )
    return wrap_model("rl_inference_sub", body)


def main() -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    models_dir = (
        sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "models")
    )
    models_dir = os.path.normpath(models_dir)
    os.makedirs(models_dir, exist_ok=True)
    for filename, data in (
        ("add_bias.onnx", build_add_model()),
        ("sub.onnx", build_sub_model()),
    ):
        path = os.path.join(models_dir, filename)
        with open(path, "wb") as handle:
            handle.write(data)
        print("wrote %s (%d bytes)" % (path, len(data)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
