// Structs

// Fix data types
struct PushConstants {
    int nTotalBins
    // float fBinSize,
    // float fCosHeading,
    // float fSinHeading,
    // double dRoverEasting,
    // double dRoverNorthing,
    // double dRoverAltitude
};

struct Cost
{
    float cost;
    float log_odds;
};

struct CostMapGrid
{
    double dEasting;
    double dNorthing;
    Cost cost;
};

// Bindings
[[vk::binding(0, 0)]] RWStructuredBuffer<float4> varianceBins;
[[vk::binding(1, 0)]] RWStructuredBuffer<CostMapGrid> costMap;

// Push Constant
[[vk::push_constant]] PushConstants pc;

// Shader
[numthreads(64,1,1)]
void ScoreBins(uint3 id : SV_DispatchThreadID) {
    if (id.x >= pc.totalPoints)
        return;

    // Go through every bin, compute variance, and update cost with log-odds and cost
}