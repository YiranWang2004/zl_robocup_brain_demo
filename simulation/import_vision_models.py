"""Import the RGB-D models from the Dancer release's Git LFS history."""

import ast
import hashlib
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import onnx
from onnx import TensorProto, helper

SOURCE_COMMIT = "e4a354535388ecc14fee671462e9b69ac314763b"
DETECTOR = "sim_data_det_0126.onnx"
SEGMENTOR = "sim_data_seg_0126.onnx"
Z01_DETECTOR = "sim_data_det_0126_z01.onnx"
SOURCE_HASHES = {
    DETECTOR: "4410f04175bb3a7bc79ed7cfce2a5ab0e9c695be8cb488fbfd9d5619dc492005",
    SEGMENTOR: "fdcfa2cbda43a218d8614d2d119e063789a5656d202f460c7e3a78ee9447ee46",
}
# VisionNode's class order, paired with the labels in the source model.
LABELS = (
    ("Ball", "Ball"), ("Goalpost", "Goalpost"), ("LCross", "L_cross"),
    ("TCross", "T_cross"), ("XCross", "X_cross"), ("PenaltyPoint", "Penalty_point"),
    ("Opponent", "Opponent"), ("Person", "Person"),
)


def import_original(source: Path, destination: Path) -> None:
    repo_path = f"src/vision/model/{destination.name}"
    pointer = subprocess.check_output(
        ["git", "show", f"{SOURCE_COMMIT}:{repo_path}"], cwd=source)
    with destination.open("wb") as model:
        subprocess.run(["git", "lfs", "smudge", repo_path], cwd=source,
                       input=pointer, stdout=model, check=True)
    if hashlib.sha256(destination.read_bytes()).hexdigest() != SOURCE_HASHES[destination.name]:
        raise RuntimeError(f"Unexpected contents for {repo_path}; check the release repo's Git LFS objects")


def reorder_detector(source: Path, destination: Path) -> None:
    model = onnx.load(source)
    graph = model.graph
    names = next(entry for entry in model.metadata_props if entry.key == "names")
    source_labels = {label: index for index, label in ast.literal_eval(names.value).items()}
    output = graph.output[0]
    output_name = output.name
    class_channels = list(range(4, 4 + len(source_labels)))
    reordered_channels = [0, 1, 2, 3] + [4 + source_labels[old] for _, old in LABELS]
    graph.initializer.extend([
        helper.make_tensor("z01_class_channels", TensorProto.INT64, [len(class_channels)], class_channels),
        helper.make_tensor("z01_order", TensorProto.INT64, [len(reordered_channels)], reordered_channels),
        helper.make_tensor("z01_marker_id", TensorProto.INT64, [], [source_labels["BR_marker"]]),
        helper.make_tensor("z01_zero", TensorProto.FLOAT, [], [0.0]),
    ])
    # Drop proposals whose top class is the unsupported Dancer marker.
    graph.node.extend([
        helper.make_node("Gather", [output_name, "z01_class_channels"], ["z01_scores"], axis=1),
        helper.make_node("ArgMax", ["z01_scores"], ["z01_class"], axis=1, keepdims=1),
        helper.make_node("Equal", ["z01_class", "z01_marker_id"], ["z01_skip"]),
        helper.make_node("Gather", [output_name, "z01_order"], ["z01_sorted"], axis=1),
        helper.make_node("Where", ["z01_skip", "z01_zero", "z01_sorted"], ["z01_boxes"]),
    ])
    output.name = "z01_boxes"
    output.type.tensor_type.shape.dim[1].dim_value = len(reordered_channels)
    names.value = repr({i: label for i, (label, _) in enumerate(LABELS)})
    onnx.checker.check_model(model)
    onnx.save(model, destination)


def main(source: Path) -> None:
    target = Path(__file__).resolve().parents[1] / "src/vision/model"
    target.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target) as temporary:
        staging = Path(temporary)
        for name in SOURCE_HASHES:
            import_original(source, staging / name)
        reorder_detector(staging / DETECTOR, staging / Z01_DETECTOR)
        for name in (Z01_DETECTOR, SEGMENTOR):
            (staging / name).replace(target / name)
    print(f"Installed RGB-D models in {target}")


if __name__ == "__main__":
    try:
        main(Path(sys.argv[1]))
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
