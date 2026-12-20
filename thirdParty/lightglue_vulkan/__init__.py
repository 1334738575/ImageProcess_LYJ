"""NumPy interface to the SuperPoint, LightGlue and XFeat Vulkan runtime."""

import ctypes as ct
import sys
import weakref
from pathlib import Path

import numpy as np


class _Image(ct.Structure):
    _fields_ = [("pixels", ct.c_void_p), ("width", ct.c_uint32), ("height", ct.c_uint32),
                ("channels", ct.c_uint32), ("row_bytes", ct.c_uint32)]


class _Features(ct.Structure):
    _fields_ = [("count", ct.c_uint32), ("width", ct.c_float), ("height", ct.c_float),
                ("keypoints", ct.c_void_p), ("descriptors", ct.c_void_p)]


class _Options(ct.Structure):
    _fields_ = [("max_layers", ct.c_uint32), ("filter_threshold", ct.c_float),
                ("depth_confidence", ct.c_float), ("width_confidence", ct.c_float)]


def _library(directory):
    if directory is None:
        directory = Path(__file__).resolve().parents[3] / "build/bin/Release"
    directory = Path(directory).resolve()
    name = {"win32": "lightglue_vk.dll", "darwin": "liblightglue_vk.dylib"}.get(
        sys.platform, "liblightglue_vk.so"
    )
    lib = ct.CDLL(str(directory / name))
    lib.lgvk_create.argtypes = [ct.c_char_p]
    lib.lgvk_create.restype = ct.c_void_p
    lib.lgvk_destroy.argtypes = [ct.c_void_p]
    lib.lgvk_destroy.restype = None
    lib.lgvk_device.argtypes = [ct.c_void_p]
    lib.lgvk_device.restype = ct.c_char_p
    lib.lgvk_error.argtypes = []
    lib.lgvk_error.restype = ct.c_char_p
    lib.lgvk_match.argtypes = [ct.c_void_p, _Features, _Features, _Options,
                              ct.c_void_p, ct.POINTER(ct.c_uint32)]
    lib.lgvk_match.restype = ct.c_int
    return lib, str(directory).encode("utf-8")


def _pixels(image):
    image = np.ascontiguousarray(image)
    if image.dtype != np.uint8 or not (image.ndim == 2 or
                                        (image.ndim == 3 and image.shape[2] in (1, 3))):
        raise ValueError("Expected uint8 grayscale or RGB pixels")
    h, w = image.shape[:2]
    pixels = _Image(image.ctypes.data, w, h, 1 if image.ndim == 2 else image.shape[2], image.strides[0])
    pixels.array = image
    return pixels


class VulkanXFeat:
    """Sparse XFeat extraction and mutual nearest neighbors. Use one context per thread."""

    def __init__(self, directory=None, *, weights=None, max_keypoints=4096, detection_threshold=0.05):
        if not 1 <= max_keypoints <= 8192:
            raise ValueError("Vulkan XFeat supports 1 to 8192 keypoints")
        self.max_keypoints = max_keypoints
        self.detection_threshold = detection_threshold
        lib, path = _library(directory)
        lib.lgvk_create_xfeat.argtypes = [ct.c_char_p, ct.c_char_p]
        lib.lgvk_create_xfeat.restype = ct.c_void_p
        lib.lgvk_destroy_xfeat.argtypes = [ct.c_void_p]
        lib.lgvk_destroy_xfeat.restype = None
        lib.lgvk_xfeat_device.argtypes = [ct.c_void_p]
        lib.lgvk_xfeat_device.restype = ct.c_char_p
        lib.lgvk_xfeat_extract.argtypes = [ct.c_void_p, _Image, ct.c_uint32, ct.c_float,
                                          ct.c_void_p, ct.c_void_p, ct.c_void_p]
        lib.lgvk_xfeat_extract.restype = ct.c_int
        lib.lgvk_xfeat_match.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_uint32, ct.c_void_p,
                                        ct.c_uint32, ct.c_float, ct.c_void_p]
        lib.lgvk_xfeat_match.restype = ct.c_int
        self._lib = lib
        packed = str(Path(weights).resolve()).encode("utf-8") if weights is not None else None
        self._handle = lib.lgvk_create_xfeat(path, packed)
        if not self._handle:
            raise RuntimeError(lib.lgvk_error().decode("utf-8", "replace"))
        self._cleanup = weakref.finalize(self, lib.lgvk_destroy_xfeat, self._handle)
        self.device = lib.lgvk_xfeat_device(self._handle).decode("utf-8", "replace")

    def extract(self, image):
        """Return keypoints [N,2], scores [N] and normalized descriptors [N,64]."""
        pixels = _pixels(image)
        if min(pixels.width, pixels.height) < 32:
            raise ValueError("XFeat requires at least 32 pixels per dimension")
        xy = np.empty((self.max_keypoints, 2), np.float32)
        desc = np.empty((self.max_keypoints, 64), np.float32)
        scores = np.empty(self.max_keypoints, np.float32)
        count = self._lib.lgvk_xfeat_extract(self._handle, pixels, self.max_keypoints,
                                             self.detection_threshold, xy.ctypes.data,
                                             desc.ctypes.data, scores.ctypes.data)
        if count < 0:
            raise RuntimeError(self._lib.lgvk_error().decode("utf-8", "replace"))
        return {"keypoints": xy[:count].copy(), "descriptors": desc[:count].copy(),
                "scores": scores[:count].copy()}

    def match(self, first, second, min_cossim=0.82):
        """Match two [N,64] descriptor arrays, returning two vectors of original indices."""
        a = np.ascontiguousarray(first, dtype=np.float32)
        b = np.ascontiguousarray(second, dtype=np.float32)
        for array in (a, b):
            if array.ndim != 2 or array.shape[1] != 64 or len(array) > 8192:
                raise ValueError("Expected XFeat descriptors [N,64] with N <= 8192")
        results = np.empty(min(len(a), len(b)), dtype=[("pair", "=u4", (2,)), ("score", "=f4")])
        count = self._lib.lgvk_xfeat_match(self._handle, a.ctypes.data, len(a), b.ctypes.data,
                                           len(b), min_cossim, results.ctypes.data)
        if count < 0:
            raise RuntimeError(self._lib.lgvk_error().decode("utf-8", "replace"))
        pairs = results["pair"][:count].astype(np.int64)
        return pairs[:, 0], pairs[:, 1]


class VulkanSuperPoint:
    """Extract features from an RGB uint8 array [H,W,3] or a grayscale array [H,W]."""

    def __init__(self, directory=None, *, max_keypoints=8192):
        if not 1 <= max_keypoints <= 8192:
            raise ValueError("Vulkan SuperPoint supports 1 to 8192 keypoints")
        self.max_keypoints = max_keypoints
        lib, path = _library(directory)
        lib.lgvk_create_extractor.argtypes = [ct.c_char_p]
        lib.lgvk_create_extractor.restype = ct.c_void_p
        lib.lgvk_destroy_extractor.argtypes = [ct.c_void_p]
        lib.lgvk_destroy_extractor.restype = None
        lib.lgvk_extractor_device.argtypes = [ct.c_void_p]
        lib.lgvk_extractor_device.restype = ct.c_char_p
        lib.lgvk_extract.argtypes = [ct.c_void_p, _Image, ct.c_uint32, ct.c_uint32,
                                     ct.c_void_p, ct.c_void_p, ct.c_void_p]
        lib.lgvk_extract.restype = ct.c_int
        self._lib = lib
        self._handle = lib.lgvk_create_extractor(path)
        if not self._handle:
            raise RuntimeError(lib.lgvk_error().decode("utf-8", "replace"))
        self._cleanup = weakref.finalize(self, lib.lgvk_destroy_extractor, self._handle)
        self.device = lib.lgvk_extractor_device(self._handle).decode("utf-8", "replace")

    def extract(self, image, *, resize=1024):
        pixels = _pixels(image)
        w, h = pixels.width, pixels.height
        xy = np.empty((self.max_keypoints, 2), np.float32)
        desc = np.empty((self.max_keypoints, 256), np.float32)
        scores = np.empty(self.max_keypoints, np.float32)
        count = self._lib.lgvk_extract(self._handle, pixels, resize or 0, self.max_keypoints,
                                       xy.ctypes.data, desc.ctypes.data, scores.ctypes.data)
        if count < 0:
            raise RuntimeError(self._lib.lgvk_error().decode("utf-8", "replace"))
        # Release unused capacity before caching a sequence of frames.
        return {"keypoints": xy[None, :count].copy(), "descriptors": desc[None, :count].copy(),
                "keypoint_scores": scores[None, :count].copy(),
                "image_size": np.array([[w, h]], dtype=np.float32)}


def _features(feature):
    xy = np.ascontiguousarray(feature["keypoints"], dtype=np.float32)
    desc = np.ascontiguousarray(feature["descriptors"], dtype=np.float32)
    if xy.ndim == 3 and xy.shape[0] == 1:
        xy = xy[0]
    if desc.ndim == 3 and desc.shape[0] == 1:
        desc = desc[0]
    if xy.shape != (len(xy), 2) or desc.shape != (len(xy), 256):
        raise ValueError("Expected keypoints [N,2] and descriptors [N,256] for one image")
    width, height = np.asarray(feature["image_size"]).reshape(2)
    features = _Features(len(xy), width, height, xy.ctypes.data, desc.ctypes.data)
    features.arrays = (xy, desc)  # Keep any contiguous copies alive during the C call.
    return features


class VulkanLightGlue:
    """One reusable context per thread. Input arrays must be on the CPU."""

    def __init__(self, directory=None, *, max_layers=9, filter_threshold=0.1,
                 depth_confidence=0.95, width_confidence=0.99):
        self._lib, path = _library(directory)
        self._handle = self._lib.lgvk_create(path)
        if not self._handle:
            raise RuntimeError(self._lib.lgvk_error().decode("utf-8", "replace"))
        self._cleanup = weakref.finalize(self, self._lib.lgvk_destroy, self._handle)
        self.device = self._lib.lgvk_device(self._handle).decode("utf-8", "replace")
        self._options = _Options(max_layers, filter_threshold, depth_confidence, width_confidence)

    def match(self, first, second):
        """Return original index pairs [K,2], their scores [K], and executed layer count."""
        a, b = _features(first), _features(second)
        results = np.empty(min(a.count, b.count), dtype=[("pair", "=u4", (2,)), ("score", "=f4")])
        layers = ct.c_uint32()
        count = self._lib.lgvk_match(self._handle, a, b, self._options,
                                     results.ctypes.data, ct.byref(layers))
        if count < 0:
            raise RuntimeError(self._lib.lgvk_error().decode("utf-8", "replace"))
        return results["pair"][:count].astype(np.int64), results["score"][:count].copy(), layers.value
