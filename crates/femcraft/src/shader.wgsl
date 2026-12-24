struct View {
    view_proj: mat4x4<f32>,
    light: vec4<f32>,
};
@group(0) @binding(0) var<uniform> view: View;

struct Out {
    @builtin(position) position: vec4<f32>,
    @location(0) normal: vec3<f32>,
    @location(1) color: vec4<f32>,
};

@vertex
fn vs(@location(0) position: vec3<f32>, @location(1) normal: vec3<f32>, @location(2) color: vec4<f32>) -> Out {
    return Out(view.view_proj * vec4(position, 1.0), normal, color);
}

@fragment
fn fs_surface(in: Out) -> @location(0) vec4<f32> {
    // 燈光跟著相機；背面也照亮，切開的零件才看得到內側。
    let shade = 0.45 + 0.55 * abs(dot(normalize(in.normal), view.light.xyz));
    return vec4(in.color.rgb * shade, 1.0);
}

@fragment
fn fs_line(in: Out) -> @location(0) vec4<f32> {
    return vec4(in.color.rgb, 1.0);
}

// 把畫好的 3D 影像貼到 egui 給的矩形上。
@group(0) @binding(0) var image: texture_2d<f32>;

struct Blit {
    @builtin(position) position: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_blit(@builtin(vertex_index) i: u32) -> Blit {
    let uv = vec2(f32((i << 1u) & 2u), f32(i & 2u));
    return Blit(vec4(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, 0.0, 1.0), uv);
}

@fragment
fn fs_blit(in: Blit) -> @location(0) vec4<f32> {
    let size = vec2<f32>(textureDimensions(image));
    return textureLoad(image, vec2<u32>(min(in.uv * size, size - 1.0)), 0);
}
