// GroundHeight.cs — Pure C#, no UnityEngine. Per-wheel 3D ground-height sampling interface.
namespace F1Sim.Simulation
{
    /// <summary>
    /// Engine-agnostic 3D ground surface elevation interface queried independently for each wheel.
    /// Heights are measured in meters (+ upward relative to the vehicle's flat reference datum).
    /// Wheel indices: 0 = FL, 1 = FR, 2 = RL, 3 = RR.
    /// </summary>
    public interface IGroundHeightProvider
    {
        float SampleGroundHeight(int wheelIndex, float worldX, float worldZ);
    }

    /// <summary>
    /// Flat-ground fallback returning zero elevation across all wheel positions.
    /// </summary>
    public sealed class FlatGroundProvider : IGroundHeightProvider
    {
        public static readonly FlatGroundProvider Instance = new FlatGroundProvider();

        FlatGroundProvider() { }

        public float SampleGroundHeight(int wheelIndex, float worldX, float worldZ) => 0f;
    }
}
