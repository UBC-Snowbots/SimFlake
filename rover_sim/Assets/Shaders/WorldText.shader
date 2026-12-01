// Text in the world (TextMesh labels, placards, number plates): the font atlas's alpha times the vertex colour, lit like
// printed paint and depth-tested. The built-in font material (GUI/Text Shader) ignores depth, so labels showed through walls
// and props in camera images. Used through Resources/WorldText.mat (WorldText.Material), which keeps it in player builds.
Shader "SimFlake/WorldText"
{
    Properties
    {
        _MainTex ("Font Texture", 2D) = "white" {}
        _Color ("Text Color", Color) = (1,1,1,1)
        _Glossiness ("Smoothness", Range(0,1)) = 0.2
    }
    SubShader
    {
        Tags { "Queue"="Transparent" "IgnoreProjector"="True" "RenderType"="Transparent" "PreviewType"="Plane" }
        Cull Off ZWrite Off
        // labels sit a few mm in front of their boards: pull them forward a little so they never z-fight
        Offset -1, -1

        CGPROGRAM
        #pragma surface surf Standard alpha:fade noshadow nolightmap nodynlightmap nometa
        #pragma target 3.0

        sampler2D _MainTex;
        fixed4 _Color;
        half _Glossiness;

        struct Input { float2 uv_MainTex; float4 color : COLOR; };

        void surf (Input IN, inout SurfaceOutputStandard o)
        {
            fixed4 c = IN.color * _Color;
            o.Albedo = c.rgb;
            o.Metallic = 0;
            o.Smoothness = _Glossiness;
            o.Alpha = c.a * tex2D(_MainTex, IN.uv_MainTex).a;
        }
        ENDCG
    }
    Fallback Off
}
