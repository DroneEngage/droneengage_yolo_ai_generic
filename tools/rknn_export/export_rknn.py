#!/usr/bin/env python3
"""
export_rknn.py — rebuild the repo's .rknn models with the full detection head.

Runs on an x86 PC (no board needed). Reproduces the "manual" exports that
CA-0014 verified on the Radxa ROCK 5B+:

  yolo11n.onnx -> yolo11n.rknn        output [1, 84, 8400]
  yolo26n.onnx -> yolo26n.rknn        output [1, 84, 8400]  (graph cut at
                                    /model.23/Concat_3_output_0, the tensor
                                    the e2e decoder consumes)

Why the cut for yolo26n: models/yolo26n.onnx carries the end-to-end decoder
in-graph (output [1,300,6], built on TopK/OneHot/ReduceSum — ops the RKNN
toolkit cannot map). Converting it whole silently keeps only the last
supported tensor — a [1,8400] ReduceMax of the class scores, i.e. the broken
export this task replaces. Keeping the [1,84,8400] head instead puts the
same layout in the model as yolo11n / yolo26n_manual: channels 0-3 decoded
cx,cy,w,h in input pixels, channels 4-83 class probabilities — which the
rknn backend's channel-first path decodes.

Normalization is baked in via mean_values/std_values = 0/255, matching the
known-good exports: the backend feeds raw uint8 RGB (NHWC) and the runtime
scales it to [0,1].

Usage:
    python3 tools/rknn_export/export_rknn.py [--models-dir models] [--out-dir models]
                                           [--int8 --dataset-dir <images>]

Requires the pinned toolkit: pip install -r tools/rknn_export/requirements.txt
"""

import argparse
import os
import sys

import numpy as np
import onnx
from onnx.utils import extract_model


def _patch_onnx_mapping() -> None:
    """rknn-toolkit2 2.3.2 uses onnx.mapping, removed in onnx >= 1.17.
    Recreate it from helper.tensor_dtype_to_np_dtype so the pinned toolkit
    works with a current onnx install."""
    if hasattr(onnx, "mapping"):
        return
    tensor_to_np = {}
    for dtype in onnx.TensorProto.DataType.values():
        try:
            tensor_to_np[dtype] = np.dtype(onnx.helper.tensor_dtype_to_np_dtype(dtype))
        except Exception:
            pass
    np_to_tensor = {v: k for k, v in tensor_to_np.items()}

    class _Mapping:
        TENSOR_TYPE_TO_NP_TYPE = tensor_to_np
        NP_TYPE_TO_TENSOR_TYPE = np_to_tensor

    onnx.mapping = _Mapping


_patch_onnx_mapping()

# Tensor in the e2e export that holds the full channel-first detection head
# ([1, 84, 8400]: channels 0-3 = decoded x1,y1,x2,y2 in input pixels,
# channels 4-83 = class probabilities). The rknn backend consumes
# cx,cy,w,h, so the cut graph gets a small xyxy->cxcywh tail appended.
YOLO26_HEAD_TENSOR = "/model.23/Concat_3_output_0"

TARGET_PLATFORM = "rk3588"
INPUT_SIZE = 640


def export_head_onnx(onnx_path: str, tensor_name: str, out_path: str) -> None:
    """Cut an ONNX graph so `tensor_name` becomes the (only) output."""
    src = onnx.load(onnx_path)
    extract_model(
        input_path=onnx_path,
        output_path=out_path,
        input_names=[i.name for i in src.graph.input],
        output_names=[tensor_name],
        check_model=False,
    )
    # the cut tensor is a graph intermediate with no declared type; declare it
    model = onnx.load(out_path)
    out_vi = model.graph.output[0]
    out_vi.type.tensor_type.elem_type = onnx.TensorProto.FLOAT
    del out_vi.type.tensor_type.shape.dim[:]
    for d in (1, 84, 8400):
        out_vi.type.tensor_type.shape.dim.add().dim_value = d

    # Append xyxy -> cxcywh on the 4 box channels so the exported model has
    # the same layout the rknn backend decodes (and yolo11n/yolo26n_manual
    # have): cx=(x1+x2)/2, cy=(y1+y2)/2, w=x2-x1, h=y2-y1, then re-concat
    # with the 80 class channels. The source graph is opset 9, so Slice is
    # written in the old attribute form (inputs as attributes, not inputs).
    g = model.graph
    head = out_vi.name
    helper = onnx.helper

    def const_f32(name, value):
        t = onnx.numpy_helper.from_array(np.array(value, dtype="float32"), name)
        g.initializer.append(t)
        return name

    two = const_f32("rk_half", 0.5)

    parts = []
    for i in range(4):  # slice channel i out of dim1 -> [1,1,8400]
        n = helper.make_node("Slice", [head], [f"rk_ch{i}"],
                             starts=[i], ends=[i + 1], axes=[1])
        g.node.append(n)
        parts.append(f"rk_ch{i}")
    g.node.append(helper.make_node("Slice", [head], ["rk_cls"],
                                   starts=[4], ends=[84], axes=[1]))

    x1, y1, x2, y2 = parts
    g.node.append(helper.make_node("Add", [x1, x2], ["rk_cx2"]))
    g.node.append(helper.make_node("Mul", ["rk_cx2", two], ["rk_cx"]))
    g.node.append(helper.make_node("Add", [y1, y2], ["rk_cy2"]))
    g.node.append(helper.make_node("Mul", ["rk_cy2", two], ["rk_cy"]))
    g.node.append(helper.make_node("Sub", [x2, x1], ["rk_w"]))
    g.node.append(helper.make_node("Sub", [y2, y1], ["rk_h"]))
    g.node.append(helper.make_node("Concat", ["rk_cx", "rk_cy", "rk_w", "rk_h", "rk_cls"],
                                   ["output0"], axis=1))

    # swap the graph output to the new tensor
    del g.output[:]
    out2 = helper.make_tensor_value_info("output0", onnx.TensorProto.FLOAT, [1, 84, 8400])
    g.output.append(out2)

    onnx.save(model, out_path)
    onnx.checker.check_model(out_path)
    print(f"  cut {os.path.basename(onnx_path)} at {tensor_name} + xyxy->cxcywh -> {out_path} (output [1, 84, 8400])")


def convert(onnx_path: str, rknn_path: str, do_int8: bool, dataset_file: str) -> None:
    """onnx -> rknn for RK3588. mean/std bakes uint8->[0,1] normalization."""
    from rknn.api import RKNN  # imported lazily: heavy dep

    rknn = RKNN(verbose=False)
    rknn.config(
        mean_values=[[0, 0, 0]],
        std_values=[[255, 255, 255]],
        target_platform=TARGET_PLATFORM,
    )
    ret = rknn.load_onnx(model=onnx_path)
    if ret != 0:
        raise RuntimeError(f"load_onnx failed: {onnx_path}")
    ret = rknn.build(
        do_quantization=do_int8,
        dataset=dataset_file if do_int8 else None,
    )
    if ret != 0:
        raise RuntimeError(f"build failed: {onnx_path}")
    ret = rknn.export_rknn(rknn_path)
    if ret != 0:
        raise RuntimeError(f"export_rknn failed: {rknn_path}")
    rknn.release()
    print(f"  exported {rknn_path}" + (" (int8)" if do_int8 else " (fp16)"))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--models-dir", default="models")
    ap.add_argument("--out-dir", default="models")
    ap.add_argument("--int8", action="store_true",
                    help="quantize; needs --dataset-dir with representative images")
    ap.add_argument("--dataset-dir", default=None,
                    help="images for int8 calibration (all *.jpg/*.png inside)")
    args = ap.parse_args()

    models = os.path.abspath(args.models_dir)
    out = os.path.abspath(args.out_dir)
    os.makedirs(out, exist_ok=True)

    dataset_file = None
    if args.int8:
        if not args.dataset_dir or not os.path.isdir(args.dataset_dir):
            ap.error("--int8 needs --dataset-dir with calibration images")
        imgs = sorted(
            os.path.join(args.dataset_dir, f)
            for f in os.listdir(args.dataset_dir)
            if f.lower().endswith((".jpg", ".jpeg", ".png"))
        )
        if not imgs:
            ap.error("--dataset-dir has no images")
        dataset_file = os.path.join(out, "_rknn_dataset.txt")
        with open(dataset_file, "w") as fh:
            fh.write("\n".join(os.path.abspath(p) for p in imgs))
        print(f"int8 calibration: {len(imgs)} images")

    # yolo11n: output is already the full head.
    yolo11n_onnx = os.path.join(models, "yolo11n.onnx")
    convert(yolo11n_onnx, os.path.join(out, "yolo11n.rknn"), args.int8, dataset_file)

    # yolo26n: cut the e2e decoder off first so the head survives conversion.
    yolo26_head = os.path.join(out, "_yolo26n_head.onnx")
    export_head_onnx(os.path.join(models, "yolo26n.onnx"), YOLO26_HEAD_TENSOR, yolo26_head)
    convert(yolo26_head, os.path.join(out, "yolo26n.rknn"), args.int8, dataset_file)

    print("done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
