Shader "VRChatROS2/CameraGrid"
{
    Properties
    {
        _Handheld ("Handheld camera only", Float) = 0
        _SensorNear ("Sensor near", Float) = 0.05
        _SensorFar ("Sensor far", Float) = 8
        _ColorRT ("Color", 2D) = "black" {}
        _DepthRT ("Depth", 2D) = "black" {}
    }
    SubShader
    {
        Tags { "Queue"="Overlay+899" "RenderType"="Transparent" "DisableBatching"="True" }
        Pass
        {
            Cull Off ZWrite Off ZTest Always
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 4.0
            #include "UnityCG.cginc"

            float _VRChatCameraMode, _VRChatMirrorMode, _VRChatFaceMirrorMode;
            float _Handheld, _SensorNear, _SensorFar;
            sampler2D _ColorRT;
            float4 _ColorRT_TexelSize;
            UNITY_DECLARE_DEPTH_TEXTURE(_DepthRT);

            struct Varyings { float4 pos : SV_POSITION; float2 uv : TEXCOORD0; };

            Varyings vert(appdata_base v)
            {
                Varyings o;
                float2 pixel = float2(8, 160) + v.texcoord.xy * (_ColorRT_TexelSize.zw * float2(6, 4));
                float2 ndc = pixel / _ScreenParams.xy * float2(2, -2) + float2(-1, 1);
                o.pos = float4(ndc.x, ndc.y * _ProjectionParams.x, 0.5, 1);
                o.uv = v.texcoord.xy;
                return o;
            }

            float4 frag(Varyings input) : SV_Target
            {
                bool visible = _Handheld > 0.5 ? (_VRChatCameraMode == 1 || _VRChatCameraMode == 2)
                                                : _VRChatCameraMode == 0;
                if (!visible || _VRChatMirrorMode != 0 || _VRChatFaceMirrorMode != 0)
                    discard;
                uint2 p = (uint2)(input.uv * (_ColorRT_TexelSize.zw * float2(6, 4)));
                // Preview: 2x RGB over 2x grayscale depth. Right: 4x4 binary cell per depth.
                uint2 size = (uint2)_ColorRT_TexelSize.zw;
                bool preview = p.x < size.x * 2u;
                uint2 sensor = preview ? uint2(p.x, p.y % (size.y * 2u)) / 2u : (p - uint2(size.x * 2u, 0)) / 4u;
                float2 uv = (sensor + 0.5) / float2(size);
                uv.y = 1 - uv.y;
                if (preview && p.y < size.y * 2u) return float4(tex2D(_ColorRT, uv).rgb, 1);

                float raw = SAMPLE_DEPTH_TEXTURE(_DepthRT, uv);
                #if !defined(UNITY_REVERSED_Z)
                    raw = 1 - raw;
                #endif
                // Projection of the sensor camera, not the viewer's _ZBufferParams.
                float metres = (_SensorNear * _SensorFar) / (_SensorNear + raw * (_SensorFar - _SensorNear));
                uint z = raw > 0 ? (uint)round(metres * 500) : 0u;
                if (preview)
                {
                    float gray = z ? saturate(1 - metres / _SensorFar) : 0;
                    return float4(gray, gray, gray, 1);
                }
                uint check = (z ^ (z >> 4) ^ (z >> 8) ^ 10u) & 15u;
                uint word = (z << 4) | check;
                uint bit = (p.y % 4u) * 4u + p.x % 4u;
                float b = (word >> (15u - bit)) & 1u;
                return float4(b, b, b, 1);
            }
            ENDCG
        }
    }
    Fallback Off
}
