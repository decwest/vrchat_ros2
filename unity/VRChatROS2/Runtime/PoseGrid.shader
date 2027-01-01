// VPR1. An opt-in measurement of this renderer, independent of the OSC inputs.
// The editor enables the renderer only for the local, locked test avatar.
Shader "VRChatROS2/PoseGrid"
{
    Properties
    {
        _Compact ("Compact desktop marker", Float) = 0
        _Handheld ("Handheld camera only", Float) = 0
    }
    SubShader
    {
        Tags { "Queue"="Overlay+900" "RenderType"="Transparent" "DisableBatching"="True" }
        Pass
        {
            Cull Off ZWrite Off ZTest Always
            CGPROGRAM
            #pragma vertex vert
            #pragma fragment frag
            #pragma target 4.0
            #include "UnityCG.cginc"

            float _VRChatCameraMode, _VRChatMirrorMode, _VRChatFaceMirrorMode;
            float _Handheld, _Compact;
            uint _VRChatTimeNetworkMs;

            struct Varyings
            {
                float4 pos : SV_POSITION;
                float2 uv : TEXCOORD0;
                nointerpolation float3 origin : TEXCOORD1;
                nointerpolation float2 forward : TEXCOORD2;
            };

            Varyings vert(appdata_base v)
            {
                Varyings o;
                // 32 columns, 8 rows, 2 or 4 pixels per bit, 8 pixels from top left.
                float2 pixels = 8 + v.texcoord.xy * float2(32, 8) * (_Compact > 0.5 ? 2 : 4);
                float2 ndc = pixels / _ScreenParams.xy * float2(2, -2) + float2(-1, 1);
                o.pos = float4(ndc.x, ndc.y * _ProjectionParams.x, 0.5, 1);
                o.uv = v.texcoord.xy;
                o.origin = mul(unity_ObjectToWorld, float4(0, 0, 0, 1)).xyz;
                o.forward = normalize(mul((float3x3)unity_ObjectToWorld, float3(0, 0, 1))).xz;
                return o;
            }

            float4 frag(Varyings i) : SV_Target
            {
                bool visible = _Handheld > 0.5 ? (_VRChatCameraMode == 1 || _VRChatCameraMode == 2)
                                                : _VRChatCameraMode == 0;
                if (!visible || _VRChatMirrorMode != 0 || _VRChatFaceMirrorMode != 0)
                    discard;
                uint words[8];
                words[0] = 0x56505231u;
                words[1] = _VRChatTimeNetworkMs;
                words[2] = asuint(i.origin.x);
                words[3] = asuint(i.origin.y);
                words[4] = asuint(i.origin.z);
                words[5] = asuint(i.forward.x);
                words[6] = asuint(i.forward.y);
                uint h = 2166136261u;
                [unroll] for (int k = 0; k < 7; k++)
                    h = (h ^ words[k]) * 16777619u;
                words[7] = h;
                uint2 cell = (uint2)(i.uv * float2(32, 8));
                float bit = (words[cell.y] >> (31u - cell.x)) & 1u;
                return float4(bit, bit, bit, 1);
            }
            ENDCG
        }
    }
    Fallback Off
}
