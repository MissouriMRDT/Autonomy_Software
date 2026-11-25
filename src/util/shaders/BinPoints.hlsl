// Structs

// Fix data types
struct PushConstants {
    int nTotalPoints,
    float fBinSize,
    float fCosHeading,
    float fSinHeading,
    double dRoverEasting,
    double dRoverNorthing,
    double dRoverAltitude
};

// Bindings
[[vk::binding(0, 0)]] RWStructuredBuffer<float4> pointCloud;
[[vk::binding(1, 0)]] RWStructuredBuffer<float4>  varianceBins;

// Push Constant
[[vk::push_constant]] PushConstants pc;

// Shader
[numthreads(64,1,1)]
void BinPoints(uint3 id : SV_DispatchThreadID) {
    if (id.x >= pc.totalPoints)
        return;

    // Bin each point for next shader pass
}