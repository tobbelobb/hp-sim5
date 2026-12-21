"""Common settings for checks, packed scenes and final Cycles renders."""

import bpy as b, os


def setup(s, samples=60, render=False):
    r = s.render
    r.engine = "CYCLES"
    c = s.cycles
    c.device = "GPU"
    c.use_adaptive_sampling = True
    c.adaptive_min_samples = min(16, samples)
    c.adaptive_threshold = 0.026
    c.samples = samples
    c.use_denoising = True
    c.denoiser = "OPENIMAGEDENOISE"
    c.denoising_quality = "HIGH"
    c.denoising_input_passes = "RGB_ALBEDO_NORMAL"
    c.denoising_use_gpu = True
    c.max_bounces = 6
    c.diffuse_bounces = 3
    c.glossy_bounces = 3
    c.transmission_bounces = 5
    c.transparent_max_bounces = 8
    c.sample_clamp_indirect = 3.0
    c.sample_clamp_direct = 28.0
    c.use_animated_seed = False
    c.seed = 924
    c.blur_glossy = 0.43
    c.caustics_reflective = False
    c.caustics_refractive = False
    r.use_persistent_data = True
    r.resolution_x = 1440
    r.resolution_y = 810
    r.resolution_percentage = 100
    r.image_settings.file_format = "PNG"
    r.image_settings.color_mode = "RGB"
    r.image_settings.color_depth = "8"
    r.image_settings.compression = 8
    r.use_motion_blur = False
    if render:
        p = b.context.preferences.addons["cycles"].preferences
        p.compute_device_type = "OPTIX"
        p.refresh_devices()
        for gpu in p.devices:
            gpu.use = gpu.type == "OPTIX"
        print("Hardware", [(gpu.name, gpu.type, gpu.use) for gpu in p.devices], flush=True)
        assert any(gpu.use for gpu in p.devices), "No OptiX device is available"
