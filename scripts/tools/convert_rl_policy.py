#!/usr/bin/env python3
"""Convert the TorchScript RL policy (.pt) to ONNX and optionally MNN.

The ONNX input/output names match the names used by StateRL's inference request
(`observations` -> `actions`). MNN conversion is delegated to the upstream
MNNConvert tool (from MNN >= 3.0); set --mnnconvert or put MNNConvert on PATH.

Tested with Python 3.11, PyTorch 2.7.0 and onnx 1.20.0 (isaaclab env); the
resulting ONNX policy was run with the C++ ONNX Runtime 1.18.1 backend.
"""
import argparse
import os
import shutil
import subprocess
import sys


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True, help='TorchScript policy (.pt)')
    parser.add_argument('--onnx', required=True, help='output ONNX path')
    parser.add_argument('--mnn', default=None, help='optional output MNN path')
    parser.add_argument('--mnnconvert', default=os.environ.get('MNNCONVERT'),
                        help='MNNConvert executable (or $MNNCONVERT)')
    parser.add_argument('--obs-dim', type=int, default=270,
                        help='observation vector length (default: 270 for legacy himloco; walk_natural uses 225)')
    parser.add_argument('--opset', type=int, default=17)
    parser.add_argument('--input-name', default='observations')
    parser.add_argument('--output-name', default='actions')
    parser.add_argument('--biz-code', default='MNN')
    return parser.parse_args()


def main():
    args = parse_args()
    try:
        import torch
        import onnx
    except ImportError as exc:
        print(f'error: {exc}; use a Python env with torch + onnx (e.g. isaaclab env)', file=sys.stderr)
        return 2

    os.makedirs(os.path.dirname(os.path.abspath(args.onnx)), exist_ok=True)
    model = torch.jit.load(args.input, map_location='cpu')
    model.eval()
    dummy = torch.zeros(1, args.obs_dim, dtype=torch.float32)
    export_kwargs = dict(
        input_names=[args.input_name],
        output_names=[args.output_name],
        opset_version=args.opset,
        do_constant_folding=True,
    )
    try:
        with torch.no_grad():
            torch.onnx.export(model, dummy, args.onnx, dynamo=False, **export_kwargs)
    except TypeError:
        # PyTorch < 2.6 has no dynamo argument.
        with torch.no_grad():
            torch.onnx.export(model, dummy, args.onnx, **export_kwargs)

    onnx_model = onnx.load(args.onnx)
    onnx.checker.check_model(onnx_model)
    with torch.no_grad():
        reference = model(dummy).numpy()
    print(f'wrote {args.onnx} ({os.path.getsize(args.onnx)} bytes), '
          f'input={args.input_name}{list(dummy.shape)}, output={args.output_name}, '
          f'reference first values={reference[0, :4].tolist()}')

    if args.mnn:
        converter = args.mnnconvert or shutil.which('MNNConvert')
        if not converter:
            print('error: --mnn requested but MNNConvert was not found; build MNN with '
                  '-DMNN_BUILD_CONVERTER=ON or pass --mnnconvert', file=sys.stderr)
            return 3
        os.makedirs(os.path.dirname(os.path.abspath(args.mnn)), exist_ok=True)
        cmd = [converter, '-f', 'ONNX', '--modelFile', args.onnx,
               '--MNNModel', args.mnn, '--bizCode', args.biz_code]
        print('running:', ' '.join(cmd))
        subprocess.run(cmd, check=True)
        print(f'wrote {args.mnn} ({os.path.getsize(args.mnn)} bytes)')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
