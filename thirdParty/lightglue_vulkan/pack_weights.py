"""Pack LightGlue, SuperPoint, XFeat or ALIKED checkpoints for Vulkan inference."""

import argparse
from pathlib import Path

import torch


def write_model(output, magic, chunks):
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = output.with_suffix(output.suffix + ".tmp")
    with temporary.open("wb") as file:
        file.write(magic)
        file.writelines(chunks)
    temporary.replace(output)
    print(f"{output} ({output.stat().st_size:,} bytes)")


def pack_extractor(checkpoint: Path, output: Path) -> None:
    weights = torch.load(checkpoint, map_location="cpu", weights_only=True)
    chunks = []
    for name in ("1a", "1b", "2a", "2b", "3a", "3b", "4a", "4b", "Pa", "Pb", "Da", "Db"):
        weight = weights[f"conv{name}.weight"]
        bias = weights[f"conv{name}.bias"]
        # Store consecutive output channels in vec4s, including the dustbin.
        if name == "Pb":
            weight = torch.nn.functional.pad(weight, (0, 0, 0, 0, 0, 0, 0, 3))
            bias = torch.nn.functional.pad(bias, (0, 3))
        for tensor in (weight.permute(2, 3, 1, 0), bias):
            chunks.append(tensor.contiguous().numpy().astype("<f4", copy=False).tobytes())
    write_model(output, b"SPVKFP01", chunks)


def pack_xfeat(checkpoint: Path, output: Path) -> None:
    state = torch.load(checkpoint, map_location="cpu", weights_only=True)
    chunks = []

    def convolution(name, inputs, outputs, kernel=3, *, basic=True):
        conv = name + ".layer.0" if basic else name
        weight = state[conv + ".weight"].double()
        if tuple(weight.shape) != (outputs, inputs, kernel, kernel):
            raise ValueError(f"Unexpected XFeat layer shape for {conv}: {weight.shape}")
        if basic:
            # BasicLayer has a bias-free convolution and non-affine BatchNorm.
            bn = name + ".layer.1"
            scale = torch.rsqrt(state[bn + ".running_var"].double() + 1e-5)
            bias = -state[bn + ".running_mean"].double() * scale
            weight = weight * scale[:, None, None, None]
        else:
            bias = state[conv + ".bias"]
        if tuple(bias.shape) != (outputs,):
            raise ValueError(f"Unexpected XFeat bias shape for {conv}")
        padding = -outputs % 4
        if padding:
            weight = torch.nn.functional.pad(weight, (0, 0, 0, 0, 0, 0, 0, padding))
            bias = torch.nn.functional.pad(bias, (0, padding))
        for tensor in (weight.permute(2, 3, 1, 0), bias):
            chunks.append(tensor.contiguous().numpy().astype("<f4", copy=False).tobytes())

    convolution("skip1.1", 1, 24, 1, basic=False)
    for block, channels in enumerate(((1, 4, 8, 8, 24), (24, 24, 24), (24, 64, 64, 64),
                                      (64, 64, 64, 64), (64, 128, 128, 128, 64)), 1):
        for layer, (inputs, outputs) in enumerate(zip(channels, channels[1:])):
            kernel = 1 if (block, layer) in ((3, 2), (5, 3)) else 3
            convolution(f"block{block}.{layer}", inputs, outputs, kernel)
    for name, count, kernel, outputs in (("block_fusion", 2, 3, 64), ("heatmap_head", 2, 1, 1),
                                         ("keypoint_head", 3, 1, 65)):
        for layer in range(count):
            convolution(f"{name}.{layer}", 64, 64, kernel)
        convolution(f"{name}.{count}", 64, outputs, 1, basic=False)
    write_model(output, b"XFVKFP01", chunks)


def pack_aliked(checkpoint: Path, output: Path) -> None:
    state = torch.load(checkpoint, map_location="cpu", weights_only=True)
    dim = state["conv4.weight"].shape[1]
    if dim not in (64, 128) or state["desc_head.agg_weights"].shape != (16, dim, dim):
        raise ValueError("Expected ALIKED-T16 or ALIKED-N16")
    chunks = []

    def append(tensor):
        chunks.append(tensor.contiguous().numpy().astype("<f4", copy=False).tobytes())

    def conv(name, bn=None):
        weight = state[name + ".weight"].double()
        outputs, inputs = weight.shape[:2]
        bias = state.get(name + ".bias", torch.zeros(outputs)).double()
        if bn:
            scale = state[bn + ".weight"].double() / (state[bn + ".running_var"].double() + 1e-5).sqrt()
            weight *= scale[:, None, None, None]
            bias = (bias - state[bn + ".running_mean"].double()) * scale + state[bn + ".bias"].double()
        weight = torch.nn.functional.pad(weight, (0, 0, 0, 0, 0, -inputs % 4, 0, -outputs % 4))
        append(weight.permute(2, 3, 1, 0))
        append(torch.nn.functional.pad(bias, (0, -outputs % 4)))

    for block in range(1, 5):
        prefix = f"block{block}."
        for index in (1, 2):
            name = prefix + f"conv{index}"
            if block >= 3:
                conv(name + ".offset_conv")
                name += ".regular_conv"
            conv(name, prefix + f"bn{index}")
        if block > 1:
            conv(prefix + "downsample")
        conv(f"conv{block}")
    for i in (0, 2, 4, 6):
        conv(f"score_head.{i}")
    for layer in ("offset_conv.0", "offset_conv.2", "sf_conv"):
        conv("desc_head." + layer)
    append(state["desc_head.agg_weights"])
    write_model(output, b"AVK1T016" if dim == 64 else b"AVK1N016", chunks)


def pack(checkpoint: Path, output: Path) -> None:
    weights = torch.load(checkpoint, map_location="cpu", weights_only=True)
    chunks = []

    def append(tensor, shape):
        if tuple(tensor.shape) != shape:
            raise ValueError(f"expected {shape}, got {tuple(tensor.shape)}")
        chunks.append(tensor.contiguous().numpy().astype("<f4", copy=False).tobytes())

    def linear(name):
        return weights[name + ".weight"].float(), weights[name + ".bias"].float()

    def matrix(weight, bias, inputs, outputs):
        # Store four adjacent output channels per vec4 for the GPU outer product.
        append(weight.T, (inputs, outputs))
        append(bias, (outputs,))

    def classifier(name):
        weight, bias = linear(name)
        append(weight, (1, 256))
        append(bias.expand(4), (4,))

    append(weights["posenc.Wr.weight"], (32, 2))
    for layer in range(9):
        for kind in ("self_attn", "cross_attn"):
            prefix = f"{kind}.{layer}."
            if kind == "self_attn":
                weight, bias = linear(prefix + "Wqkv")
                # The checkpoint interleaves q, k and v per channel.
                matrix(weight.reshape(256, 3, 256).transpose(0, 1).reshape(768, 256),
                       bias.reshape(256, 3).T.reshape(768), 256, 768)
                projection, offset = linear(prefix + "out_proj")
            else:
                qk, value = linear(prefix + "to_qk"), linear(prefix + "to_v")
                matrix(torch.cat((qk[0], value[0])), torch.cat((qk[1], value[1])), 256, 512)
                projection, offset = linear(prefix + "to_out")

            # Fold the output projection into the message half of FFN[0].
            # Use double precision offline, then round the composed weights once.
            first, bias = linear(prefix + "ffn.0")
            direct, message = first.double().chunk(2, dim=1)
            folded = torch.cat((direct, message @ projection.double()), dim=1)
            matrix(folded.float(), (bias.double() + message @ offset.double()).float(), 512, 512)
            for parameter in linear(prefix + "ffn.1"):
                append(parameter, (512,))
            matrix(*linear(prefix + "ffn.3"), 512, 256)

        head = f"log_assignment.{layer}."
        matrix(*linear(head + "final_proj"), 256, 256)
        classifier(head + "matchability")
        if layer < 8:
            classifier(f"token_confidence.{layer}.token.0")

    write_model(output, b"LGVKSP01", chunks)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path)
    model = parser.add_mutually_exclusive_group()
    model.add_argument("--extractor", action="store_true", help="Pack SuperPoint convolution weights")
    model.add_argument("--xfeat", action="store_true", help="Pack sparse XFeat with fused BatchNorm")
    model.add_argument("--aliked", action="store_true", help="Pack ALIKED T16 or N16 with fused BatchNorm")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    if args.aliked:
        if not args.checkpoint:
            parser.error("--aliked requires --checkpoint")
        pack_model, default_path = pack_aliked, args.checkpoint
    elif args.xfeat:
        pack_model, default_path = pack_xfeat, root / "XFEAT/weights/xfeat.pt"
    elif args.extractor:
        pack_model, default_path = pack_extractor, root / "SP_LG/weights/superpoint_v1.pth"
    else:
        pack_model, default_path = pack, root / "SP_LG/weights/superpoint_lightglue.pth"
    pack_model(args.checkpoint or default_path, args.output)
