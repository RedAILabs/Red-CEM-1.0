using Leap71.LatticeLibrary;
using Leap71.ShapeKernel;
using PicoGK;
using System;
using System.Collections.Generic;
using System.Numerics;

namespace Red_CEM
{
    public partial class GenerativeNozzle
    {
        #region Cooling Channel Implementation

        /// <summary>
        /// Generates helical cooling channels within the nozzle wall for regenerative cooling.
        /// Channels are positioned to maximize heat transfer while maintaining structural integrity.
        /// </summary>
        /// <param name="lstInnerContour">Inner wall profile points (flow surface) in meters</param>
        /// <param name="fWallThicknessMin">Minimum wall thickness in meters (e.g., 0.002 for 2mm)</param>
        /// <param name="fWallThicknessMax">Maximum wall thickness in meters</param>
        /// <param name="nChannelCount">Number of helical channels (36-72 recommended)</param>
        /// <param name="fChannelDiameter">Channel diameter in meters (e.g., 0.0015 for 1.5mm)</param>
        /// <param name="fSafetyBuffer">Minimum clearance from walls in meters (e.g., 0.0005 for 0.5mm)</param>
        /// <returns>Voxels object containing all cooling channels for Boolean subtraction</returns>
        /// <exception cref="ArgumentException">Thrown when channels cannot physically fit within wall constraints</exception>
        /// <exception cref="InvalidOperationException">Thrown when channel validation fails</exception>
        public static Voxels AddCoolingChannels(
            List<Vector3> lstInnerContour,
            float fWallThicknessMin,
            float fWallThicknessMax,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            try
            {
                Console.WriteLine("\n=== REGENERATIVE COOLING CHANNEL GENERATION ===");
                Console.WriteLine($"Channel Count: {nChannelCount}");
                Console.WriteLine($"Channel Diameter: {fChannelDiameter * 1000:F2} mm");
                Console.WriteLine($"Wall Thickness: {fWallThicknessMin * 1000:F2} - {fWallThicknessMax * 1000:F2} mm");
                Console.WriteLine($"Safety Buffer: {fSafetyBuffer * 1000:F2} mm");

                // Step 1: Validate Input Parameters and Wall Geometry
                ValidateCoolingChannelInputs(lstInnerContour, fWallThicknessMin, fWallThicknessMax,
                    nChannelCount, fChannelDiameter, fSafetyBuffer);

                // Step 2: Calculate channel paths through wall thickness
                Console.WriteLine("\n2. Calculating helical channel paths...");
                List<List<Vector3>> lstAllChannelPaths = GenerateHelicalPaths(
                    lstInnerContour, fWallThicknessMin, fWallThicknessMax,
                    nChannelCount, fChannelDiameter, fSafetyBuffer);

                // --- FIX: SHAVE OFF FLOATING ENDS VIA PATH FILTERING ---
                // Instead of using PicoGK.Box, we filter the points in the list
                float fChamberZ = lstInnerContour[0].Z;
                float fExitZ = lstInnerContour[^1].Z;
                float fMinZ = Math.Min(fChamberZ, fExitZ);
                float fMaxZ = Math.Max(fChamberZ, fExitZ);

                foreach (var path in lstAllChannelPaths)
                {
                    // Removes any segment that extends beyond the nozzle boundaries
                    path.RemoveAll(p => p.Z < fMinZ || p.Z > fMaxZ);
                }
                // -------------------------------------------------------

                // Step 3: Create tubular geometry
                Console.WriteLine("3. Creating channel geometry...");
                Voxels voxCoolingChannels = CreateChannelVoxels(lstAllChannelPaths, fChannelDiameter);

                // Step 4: Validate channel geometry and clearances
                Console.WriteLine("4. Validating channel geometry...");
                ValidateCoolingChannels(voxCoolingChannels, lstInnerContour, fWallThicknessMin,
                    fWallThicknessMax, nChannelCount, fChannelDiameter, fSafetyBuffer);

                Console.WriteLine("\n✅ Cooling channel generation complete!");
                return voxCoolingChannels;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error generating cooling channels: {ex.Message}");
                Console.WriteLine($"Stack trace: {ex.StackTrace}");
                throw;
            }
        }

        /// <summary>
        /// Validates input parameters for cooling channel generation
        /// </summary>
        private static void ValidateCoolingChannelInputs(
            List<Vector3> lstInnerContour,
            float fWallThicknessMin,
            float fWallThicknessMax,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            Console.WriteLine("\n1. Validating cooling channel inputs...");

            // Check inner contour has sufficient points
            if (lstInnerContour == null || lstInnerContour.Count < 10)
            {
                throw new ArgumentException($"Inner contour must contain at least 10 points. Found: {lstInnerContour?.Count ?? 0}");
            }

            // Check minimum wall thickness constraint
            if (fWallThicknessMin < 0.002f) // 2.0 mm minimum
            {
                throw new ArgumentException($"Minimum wall thickness must be ≥ 2.0 mm. Provided: {fWallThicknessMin * 1000:F2} mm");
            }

            // Check maximum wall thickness constraint
            if (fWallThicknessMax < fWallThicknessMin)
            {
                throw new ArgumentException($"Maximum wall thickness must be ≥ minimum wall thickness. Min: {fWallThicknessMin * 1000:F2} mm, Max: {fWallThicknessMax * 1000:F2} mm");
            }

            // Calculate available space for channels
            float fAvailableDepth = fWallThicknessMin - 2 * fSafetyBuffer;
            float fRequiredSpace = fChannelDiameter;

            if (fRequiredSpace > fAvailableDepth)
            {
                throw new ArgumentException(
                    $"Channel diameter ({fChannelDiameter * 1000:F2}mm) + 2× safety buffer ({fSafetyBuffer * 1000:F2}mm) " +
                    $"exceeds minimum wall thickness ({fWallThicknessMin * 1000:F2}mm).\n" +
                    $"Required: {fRequiredSpace * 1000:F2} mm, Available: {fAvailableDepth * 1000:F2} mm");
            }

            // Check channel count is reasonable
            if (nChannelCount < 12 || nChannelCount > 144)
            {
                throw new ArgumentException($"Channel count must be between 12 and 144. Provided: {nChannelCount}");
            }

            // Check safety buffer is sufficient
            if (fSafetyBuffer < 0.0003f) // 0.3 mm minimum
            {
                throw new ArgumentException($"Safety buffer must be ≥ 0.3 mm. Provided: {fSafetyBuffer * 1000:F2} mm");
            }

            Console.WriteLine($"   ✓ Inner contour: {lstInnerContour.Count} points");
            Console.WriteLine($"   ✓ Wall thickness: {fWallThicknessMin * 1000:F2} - {fWallThicknessMax * 1000:F2} mm");
            Console.WriteLine($"   ✓ Channel fit: {fChannelDiameter * 1000:F2}mm channels fit with {fSafetyBuffer * 1000:F2}mm clearance");
            Console.WriteLine($"   ✓ Available depth: {fAvailableDepth * 1000:F2} mm");
        }

        /// <summary>
        /// Generates helical paths for all cooling channels
        /// </summary>
        private static List<List<Vector3>> GenerateHelicalPaths(
    List<Vector3> lstInnerContour,
    float fWallThicknessMin,
    float fWallThicknessMax,
    int nChannelCount,
    float fChannelDiameter,
    float fSafetyBuffer)
        {
            List<List<Vector3>> lstAllChannelPaths = new List<List<Vector3>>();

            // Calculate nozzle dimensions
            float fNozzleLength = Math.Abs(lstInnerContour[^1].Z - lstInnerContour[0].Z);
            float fMinRadius = float.MaxValue;
            int nThroatIndex = 0;

            // Find throat position
            for (int i = 0; i < lstInnerContour.Count; i++)
            {
                if (lstInnerContour[i].X < fMinRadius)
                {
                    fMinRadius = lstInnerContour[i].X;
                    nThroatIndex = i;
                }
            }

            Console.WriteLine($"   Flow surface throat: {fMinRadius * 1000:F2} mm at index {nThroatIndex}");

            // Calculate turns
            int nHelixTurns = Math.Max(2, nChannelCount / 24);
            float fHelixPitch = fNozzleLength / nHelixTurns;

            Console.WriteLine($"   Helix turns: {nHelixTurns}");
            Console.WriteLine($"   Helix pitch: {fHelixPitch * 1000:F0} mm/turn");

            // === FIXED: PROPER Z-BOUNDS CALCULATION ===
            float fChamberZ = lstInnerContour[0].Z;
            float fExitZ = lstInnerContour[^1].Z;
            float fMinZ = Math.Min(fChamberZ, fExitZ);
            float fMaxZ = Math.Max(fChamberZ, fExitZ);

            Console.WriteLine($"   Nozzle Z bounds: {fMinZ * 1000:F1} to {fMaxZ * 1000:F1} mm");

            // Track statistics for verification
            float fMinChannelOffset = float.MaxValue;
            float fMaxChannelOffset = float.MinValue;

            // Generate path for each channel
            for (int iChannel = 0; iChannel < nChannelCount; iChannel++)
            {
                float fThetaStart = (iChannel / (float)nChannelCount) * 2f * MathF.PI;
                List<Vector3> lstChannelPath = new List<Vector3>();

                for (int iContour = 0; iContour < lstInnerContour.Count; iContour++)
                {
                    Vector3 vecFlowPoint = lstInnerContour[iContour];

                    // === FIXED: STRICT Z-BOUNDS CHECKING ===
                    if (vecFlowPoint.Z < fMinZ || vecFlowPoint.Z > fMaxZ)
                    {
                        if (iContour > 0)
                        {
                            Console.WriteLine($"   ⚠️  Channel path stopped at Z={vecFlowPoint.Z * 1000:F1}mm");
                        }
                        break;
                    }

                    // Calculate local wall thickness
                    float fWallThicknessLocal = CalculateLocalWallThickness(
                        iContour, nThroatIndex, lstInnerContour.Count,
                        fWallThicknessMin, fWallThicknessMax);

                    float fStructuralThickness = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecFlowPoint.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    // Channel position logic
                    float fMinStructuralOffset = fStructuralThickness;
                    float fDesiredOffset = fMinStructuralOffset + fSafetyBuffer + (fChannelDiameter / 2f);
                    float fMaxPossibleOffset = fWallThicknessLocal - fSafetyBuffer - (fChannelDiameter / 2f);
                    float fChannelOffset = Math.Min(fDesiredOffset, fMaxPossibleOffset);
                    fChannelOffset = Math.Max(fChannelOffset, fMinStructuralOffset);

                    // Track statistics
                    fMinChannelOffset = Math.Min(fMinChannelOffset, fChannelOffset);
                    fMaxChannelOffset = Math.Max(fMaxChannelOffset, fChannelOffset);

                    float fChannelRadius = vecFlowPoint.X + fChannelOffset;

                    // Verify channel is properly positioned in wall
                    float fDistanceToInner = fChannelRadius - vecFlowPoint.X - fChannelDiameter / 2f;
                    float fDistanceToOuter = (vecFlowPoint.X + fWallThicknessLocal) - fChannelRadius - fChannelDiameter / 2f;

                    if (fDistanceToInner < fSafetyBuffer || fDistanceToOuter < fSafetyBuffer)
                    {
                        Console.WriteLine($"⚠️  Warning: Channel too close to wall at i={iContour}");
                        Console.WriteLine($"    Inner clearance: {fDistanceToInner * 1000:F2}mm (min {fSafetyBuffer * 1000:F2}mm)");
                        Console.WriteLine($"    Outer clearance: {fDistanceToOuter * 1000:F2}mm (min {fSafetyBuffer * 1000:F2}mm)");
                    }

                    // Helical calculation
                    float fZNormalized = (vecFlowPoint.Z - lstInnerContour[0].Z) / fNozzleLength;
                    float fTheta = fThetaStart + fZNormalized * nHelixTurns * 2f * MathF.PI;

                    Vector3 vecChannelPoint = new Vector3(
                        fChannelRadius * MathF.Cos(fTheta),
                        fChannelRadius * MathF.Sin(fTheta),
                        vecFlowPoint.Z);

                    lstChannelPath.Add(vecChannelPoint);
                }

                lstAllChannelPaths.Add(lstChannelPath);
            }

            Console.WriteLine($"   Channel offset range: {fMinChannelOffset * 1000:F2} - {fMaxChannelOffset * 1000:F2} mm from inner surface");
            Console.WriteLine($"   Generated {lstAllChannelPaths.Count} helical paths");

            if (lstAllChannelPaths.Count > 0)
                Console.WriteLine($"   Points per path: {lstAllChannelPaths[0].Count}");

            // Clean up invalid points
            foreach (var path in lstAllChannelPaths)
            {
                path.RemoveAll(p => float.IsInfinity(p.X) || float.IsInfinity(p.Y) ||
                                   float.IsInfinity(p.Z) || float.IsNaN(p.X) ||
                                   float.IsNaN(p.Y) || float.IsNaN(p.Z));
            }

            // Remove empty paths
            lstAllChannelPaths.RemoveAll(path => path.Count < 2);

            Console.WriteLine($"   Validated {lstAllChannelPaths.Count} helical paths");

            return lstAllChannelPaths;
        }

        /// <summary>
        /// Calculates local wall thickness at a given contour index
        /// Thicker at throat, thinner toward exit
        /// </summary>
        private static float CalculateLocalWallThickness(
            int iContour, int nThroatIndex, int nTotalPoints,
            float fWallThicknessMin, float fWallThicknessMax)
        {
            if (iContour <= nThroatIndex)
            {
                // Convergent section and throat: use maximum thickness
                return fWallThicknessMax;
            }
            else
            {
                // Divergent section: linear interpolation from max to min
                float fProgress = (iContour - nThroatIndex) / (float)(nTotalPoints - nThroatIndex - 1);
                return fWallThicknessMax - fProgress * (fWallThicknessMax - fWallThicknessMin);
            }
        }

        /// <summary>
        /// Calculates channel radius within wall thickness for optimal heat transfer
        /// </summary>
        private static float CalculateChannelRadius(
            float fInnerRadius, float fLocalWallThickness,
            float fChannelDiameter, float fSafetyBuffer)
        {
            // Position channel for maximum heat transfer (closer to hot inner wall)
            // Using thermal-optimized positioning: 40% of wall thickness from inner surface
            float fThermalOptimalOffset = 0.4f * fLocalWallThickness;

            // Apply minimum safety buffer constraint
            float fMinOffset = fSafetyBuffer + fChannelDiameter / 2f;

            // Use whichever is larger (ensures both thermal optimization and safety)
            float fChannelOffset = Math.Max(fThermalOptimalOffset, fMinOffset);

            // Ensure channel doesn't exceed outer wall
            float fMaxOffset = fLocalWallThickness - fSafetyBuffer - fChannelDiameter / 2f;
            fChannelOffset = Math.Min(fChannelOffset, fMaxOffset);

            return fInnerRadius + fChannelOffset;
        }

        /// <summary>
        /// Creates voxel geometry for cooling channels using Leap71 Lattice
        /// </summary>
        private static Voxels CreateChannelVoxels(List<List<Vector3>> lstAllChannelPaths, float fChannelDiameter)
        {
            try
            {
                Lattice oChannelLattice = new Lattice();

                foreach (List<Vector3> lstPath in lstAllChannelPaths)
                {
                    for (int i = 0; i < lstPath.Count - 1; i++)
                    {
                        Vector3 vecStart = ConvertToMillimeters(lstPath[i]);
                        Vector3 vecEnd = ConvertToMillimeters(lstPath[i + 1]);
                        float fDiameterMM = fChannelDiameter * 1000f;

                        // Add beam to lattice (constant diameter along entire path)
                        oChannelLattice.AddBeam(vecStart, vecEnd, fDiameterMM, fDiameterMM);
                    }
                }

                // Convert lattice to voxels
                Voxels voxChannels = new Voxels(oChannelLattice);

                // Calculate total channel length for analysis
                float fTotalLength = CalculateTotalChannelLength(lstAllChannelPaths);
                Console.WriteLine($"   Total channel length: {fTotalLength:F2} m");
                Console.WriteLine($"   Estimated pressure drop: {EstimatePressureDrop(fTotalLength, fChannelDiameter):F2} MPa");

                return voxChannels;
            }
            catch (Exception ex)
            {
                throw new InvalidOperationException($"Failed to create channel lattice: {ex.Message}", ex);
            }
        }

        /// <summary>
        /// Converts meters to millimeters for PicoGK
        /// </summary>
        private static Vector3 ConvertToMillimeters(Vector3 vecPointMeters)
        {
            return new Vector3(vecPointMeters.X * 1000f, vecPointMeters.Y * 1000f, vecPointMeters.Z * 1000f);
        }

        /// <summary>
        /// Calculates total length of all cooling channels
        /// </summary>
        private static float CalculateTotalChannelLength(List<List<Vector3>> lstAllChannelPaths)
        {
            float fTotalLength = 0f;

            foreach (List<Vector3> lstPath in lstAllChannelPaths)
            {
                for (int i = 0; i < lstPath.Count - 1; i++)
                {
                    fTotalLength += Vector3.Distance(lstPath[i], lstPath[i + 1]);
                }
            }

            return fTotalLength;
        }

        /// <summary>
        /// Estimates pressure drop through cooling channels using Darcy-Weisbach equation
        /// </summary>
        private static float EstimatePressureDrop(float fTotalLength, float fChannelDiameter)
        {
            // Darcy-Weisbach: ΔP = f * (L/D) * (ρ*v²/2)
            const float fFrictionFactor = 0.02f;      // Turbulent flow in smooth tubes
            const float fCoolantDensity = 800f;       // RP-1 density (kg/m³)
            const float fFlowVelocity = 20f;          // Typical coolant velocity (m/s)

            float fLengthToDiameter = fTotalLength / fChannelDiameter;
            float fDynamicPressure = 0.5f * fCoolantDensity * fFlowVelocity * fFlowVelocity;

            return (fFrictionFactor * fLengthToDiameter * fDynamicPressure) / 1e6f; // Convert to MPa
        }

        /// <summary>
        /// Validates cooling channel geometry against all constraints
        /// </summary>
        private static void ValidateCoolingChannels(
            Voxels voxChannels,
            List<Vector3> lstInnerContour,
            float fWallThicknessMin,
            float fWallThicknessMax,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            Console.WriteLine("\n=== COOLING CHANNEL VALIDATION ===");

            // 1. Check channel spacing and web thickness
            ValidateChannelSpacing(lstInnerContour, nChannelCount, fChannelDiameter, fSafetyBuffer);

            // 2. Check clearances from inner and outer walls
            ValidateWallClearances(lstInnerContour, fWallThicknessMin, fWallThicknessMax,
                nChannelCount, fChannelDiameter, fSafetyBuffer);

            // 3. Check geometric validity
            ValidateChannelGeometry(voxChannels);

            Console.WriteLine("✅ Cooling channel validation passed");
        }

        /// <summary>
        /// Validates tangential spacing between adjacent channels
        /// </summary>
        private static void ValidateChannelSpacing(
            List<Vector3> lstInnerContour,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            // Sample at throat (worst case - smallest circumference)
            float fThroatRadius = float.MaxValue;
            foreach (Vector3 vecPoint in lstInnerContour)
            {
                if (vecPoint.X < fThroatRadius)
                    fThroatRadius = vecPoint.X;
            }

            float fTangentialSpacing = (2f * MathF.PI * fThroatRadius) / nChannelCount;
            float fRequiredWebThickness = fChannelDiameter + 0.0005f; // Channel + 0.5mm minimum web

            if (fTangentialSpacing < fRequiredWebThickness)
            {
                throw new InvalidOperationException(
                    $"Insufficient web thickness between channels at throat.\n" +
                    $"Available: {fTangentialSpacing * 1000:F2} mm, Required: {fRequiredWebThickness * 1000:F2} mm\n" +
                    $"Consider: Reduce channel count, decrease diameter, or increase throat radius");
            }

            // Calculate ligament efficiency (structural integrity metric)
            float fLigamentEfficiency = (fTangentialSpacing - fChannelDiameter) / fTangentialSpacing;

            Console.WriteLine($"   Tangential spacing: {fTangentialSpacing * 1000:F2} mm");
            Console.WriteLine($"   Web thickness: {(fTangentialSpacing - fChannelDiameter) * 1000:F2} mm");
            Console.WriteLine($"   Ligament efficiency: {fLigamentEfficiency * 100:F1}% {(fLigamentEfficiency >= 0.3f ? "✓" : "✗")}");

            if (fLigamentEfficiency < 0.3f)
            {
                Console.WriteLine("⚠️  Warning: Low ligament efficiency (<30%) may compromise structural integrity");
            }
        }

        /// <summary>
        /// Validates minimum clearances from inner and outer walls
        /// </summary>
        private static void ValidateWallClearances(
            List<Vector3> lstInnerContour,
            float fWallThicknessMin,
            float fWallThicknessMax,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            int nThroatIndex = 0;
            float fMinRadius = float.MaxValue;

            // Find throat
            for (int i = 0; i < lstInnerContour.Count; i++)
            {
                if (lstInnerContour[i].X < fMinRadius)
                {
                    fMinRadius = lstInnerContour[i].X;
                    nThroatIndex = i;
                }
            }

            // Check clearance at throat (critical region)
            Vector3 vecThroatPoint = lstInnerContour[nThroatIndex];
            float fWallThicknessThroat = fWallThicknessMax;
            float fChannelRadius = CalculateChannelRadius(
                vecThroatPoint.X, fWallThicknessThroat, fChannelDiameter, fSafetyBuffer);

            float fClearanceToInner = fChannelRadius - vecThroatPoint.X - fChannelDiameter / 2f;
            float fClearanceToOuter = vecThroatPoint.X + fWallThicknessThroat - fChannelRadius - fChannelDiameter / 2f;

            Console.WriteLine($"   Throat clearance - Inner: {fClearanceToInner * 1000:F2} mm, Outer: {fClearanceToOuter * 1000:F2} mm");

            if (fClearanceToInner < fSafetyBuffer || fClearanceToOuter < fSafetyBuffer)
            {
                throw new InvalidOperationException(
                    $"Insufficient wall clearance at throat.\n" +
                    $"Required: ≥{fSafetyBuffer * 1000:F2} mm, Actual: Inner={fClearanceToInner * 1000:F2} mm, Outer={fClearanceToOuter * 1000:F2} mm");
            }

            // Check clearance at exit
            Vector3 vecExitPoint = lstInnerContour[^1];
            float fWallThicknessExit = fWallThicknessMin;
            fChannelRadius = CalculateChannelRadius(
                vecExitPoint.X, fWallThicknessExit, fChannelDiameter, fSafetyBuffer);

            fClearanceToInner = fChannelRadius - vecExitPoint.X - fChannelDiameter / 2f;
            fClearanceToOuter = vecExitPoint.X + fWallThicknessExit - fChannelRadius - fChannelDiameter / 2f;

            Console.WriteLine($"   Exit clearance - Inner: {fClearanceToInner * 1000:F2} mm, Outer: {fClearanceToOuter * 1000:F2} mm");

            if (fClearanceToInner < fSafetyBuffer || fClearanceToOuter < fSafetyBuffer)
            {
                throw new InvalidOperationException(
                    $"Insufficient wall clearance at exit.\n" +
                    $"Required: ≥{fSafetyBuffer * 1000:F2} mm, Actual: Inner={fClearanceToInner * 1000:F2} mm, Outer={fClearanceToOuter * 1000:F2} mm");
            }
        }

        /// <summary>
        /// Validates geometric properties of the channel voxels
        /// </summary>
        private static void ValidateChannelGeometry(Voxels voxChannels)
        {
            // Convert to mesh for analysis
            Mesh mshChannels = new Mesh(voxChannels);

            // Check volume is positive
            float fVolumeMM3 = CalculateMeshVolume(mshChannels);

            if (fVolumeMM3 <= 0)
            {
                throw new InvalidOperationException("Cooling channels have zero or negative volume");
            }

            Console.WriteLine($"   Channel volume: {fVolumeMM3:N0} mm³");
            Console.WriteLine($"   Triangle count: {mshChannels.nTriangleCount()}");

            // Check triangle quality (basic check)
            if (mshChannels.nTriangleCount() < 100)
            {
                Console.WriteLine("⚠️  Warning: Low triangle count may indicate geometry issues");
            }
        }

        #endregion

        #region Integration Method for Complete Nozzle with Cooling Channels

        /// <summary>
        /// Generates complete nozzle geometry with integrated cooling channels
        /// </summary>

        public static Voxels GenerateNozzleWithCoolingChannels(
    RocketNozzleLogic oPhysics,
    int nChannelCount = 48,
    float fChannelDiameter = 0.0015f,
    float fSafetyBuffer = 0.0005f,
    uint nVoxelResolution = DEFAULT_VOXEL_RESOLUTION)
        {
            try
            {
                Console.WriteLine("\n=== GENERATING NOZZLE WITH INTEGRATED COOLING CHANNELS ===");

                // Step 1: Generate flow surface contour (inner wall)
                Console.WriteLine("\n1. Generating flow surface contour...");
                List<Vector3> lstFlowContour = CreateBellNozzleContour(
                    fThroatRadius: oPhysics.fThroatRadius,
                    fExitRadius: oPhysics.fExitRadius,
                    fNozzleLength: oPhysics.fNozzleLength,
                    fConvergenceAngle: CONVERGENCE_ANGLE,
                    fDivergenceAngle: DIVERGENCE_ANGLE,
                    nContourPoints: DEFAULT_CONTOUR_POINTS);

                // Verify throat
                float fMinRadius = float.MaxValue;
                foreach (var point in lstFlowContour)
                {
                    if (point.X < fMinRadius) fMinRadius = point.X;
                }
                Console.WriteLine($"   Flow surface throat radius: {fMinRadius * 1000:F2} mm");

                // Step 2: Calculate wall thickness for each point
                Console.WriteLine("\n2. Calculating variable wall thickness...");
                List<Vector3> lstInnerWall = new List<Vector3>();
                List<float> lstWallThickness = new List<float>();

                float fTotalChannelDepth = fChannelDiameter + 2f * fSafetyBuffer;

                for (int i = 0; i < lstFlowContour.Count; i++)
                {
                    Vector3 vecFlow = lstFlowContour[i];

                    // Calculate structural thickness (minimum 2.5mm for cooling channels)
                    float fStructuralThickness = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecFlow.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    // Ensure we have space for cooling channels
                    float fTotalThickness = Math.Max(fStructuralThickness, fTotalChannelDepth);
                    fTotalThickness = Math.Clamp(fTotalThickness, 0.004f, 0.010f); // 4-10mm total

                    // Create inner wall point (inner surface of cooling channel)
                    float fInnerWallRadius = vecFlow.X + (fTotalThickness - fTotalChannelDepth);
                    lstInnerWall.Add(new Vector3(fInnerWallRadius, 0, vecFlow.Z));
                    lstWallThickness.Add(fTotalThickness);
                }

                // Step 3: Create outer wall (inner wall + cooling channel space)
                Console.WriteLine("3. Creating outer wall with cooling space...");
                List<Vector3> lstOuterWall = new List<Vector3>();
                for (int i = 0; i < lstInnerWall.Count; i++)
                {
                    Vector3 vecInner = lstInnerWall[i];
                    float fThickness = lstWallThickness[i];
                    lstOuterWall.Add(new Vector3(vecInner.X + fThickness, 0, vecInner.Z));
                }

                // Step 4: Generate SOLID nozzle (inner wall to outer wall)
                Console.WriteLine("4. Generating solid nozzle wall...");
                Voxels voxSolidWall = CreateHollowShell(
                    lstOuterContour: lstOuterWall,
                    lstInnerContour: lstInnerWall,  // This creates a SOLID wall between inner and outer
                    nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                // Step 5: Generate cooling channel paths INSIDE the solid wall
                Console.WriteLine("5. Generating cooling channel paths...");
                List<List<Vector3>> lstAllChannelPaths = new List<List<Vector3>>();

                // Calculate nozzle dimensions
                float fNozzleLength = Math.Abs(lstFlowContour[^1].Z - lstFlowContour[0].Z);
                int nHelixTurns = Math.Max(2, nChannelCount / 24);
                float fHelixPitch = fNozzleLength / nHelixTurns;

                for (int iChannel = 0; iChannel < nChannelCount; iChannel++)
                {
                    float fThetaStart = (iChannel / (float)nChannelCount) * 2f * MathF.PI;
                    List<Vector3> lstChannelPath = new List<Vector3>();

                    for (int iContour = 0; iContour < lstFlowContour.Count; iContour++)
                    {
                        Vector3 vecFlow = lstFlowContour[iContour];
                        float fThickness = lstWallThickness[iContour];

                        // Position channel in middle of cooling layer
                        float fChannelOffset = (lstInnerWall[iContour].X + fThickness / 2) - vecFlow.X;
                        fChannelOffset = Math.Clamp(fChannelOffset, fSafetyBuffer, fThickness - fSafetyBuffer - fChannelDiameter / 2);

                        float fChannelRadius = vecFlow.X + fChannelOffset;

                        // Helical calculation
                        float fZNormalized = (vecFlow.Z - lstFlowContour[0].Z) / fNozzleLength;
                        float fTheta = fThetaStart + fZNormalized * nHelixTurns * 2f * MathF.PI;

                        Vector3 vecChannelPoint = new Vector3(
                            fChannelRadius * MathF.Cos(fTheta),
                            fChannelRadius * MathF.Sin(fTheta),
                            vecFlow.Z);

                        lstChannelPath.Add(vecChannelPoint);
                    }

                    // Remove invalid points
                    lstChannelPath.RemoveAll(p => float.IsInfinity(p.X) || float.IsInfinity(p.Y) ||
                                                 float.IsInfinity(p.Z) || float.IsNaN(p.X) ||
                                                 float.IsNaN(p.Y) || float.IsNaN(p.Z));

                    if (lstChannelPath.Count >= 2)
                        lstAllChannelPaths.Add(lstChannelPath);
                }

                Console.WriteLine($"   Generated {lstAllChannelPaths.Count} valid helical paths");

                // Step 6: Create cooling channel geometry and carve into wall
                Console.WriteLine("6. Carving cooling channels...");
                if (lstAllChannelPaths.Count > 0)
                {
                    Voxels voxCoolingChannels = CreateChannelVoxels(lstAllChannelPaths, fChannelDiameter);

                    // Subtract channels from SOLID wall
                    Voxels voxChannelledWall = new Voxels(voxSolidWall);
                    voxChannelledWall.BoolSubtract(voxCoolingChannels);

                    // Now create the actual hollow nozzle by subtracting inner flow surface
                    Voxels voxInnerFlow = CreateCylindricalVoxels(
                        ConvertToMillimetersList(lstFlowContour),
                        DEFAULT_REVOLUTION_SEGMENTS);

                    voxChannelledWall.BoolSubtract(voxInnerFlow);
                    voxSolidWall = voxChannelledWall;
                }
                else
                {
                    Console.WriteLine("   Warning: No valid cooling channels generated");
                    // Create hollow nozzle without cooling channels
                    Voxels voxInnerFlow = CreateCylindricalVoxels(
                        ConvertToMillimetersList(lstFlowContour),
                        DEFAULT_REVOLUTION_SEGMENTS);
                    voxSolidWall.BoolSubtract(voxInnerFlow);
                }

                // Step 7: Add mounting flange
                Console.WriteLine("7. Adding mounting flange...");
                float fFlangeRadius = lstOuterWall[0].X + 0.020f;
                Voxels voxFinalNozzle = AddMountingFlange(
                    voxNozzle: voxSolidWall,
                    fFlangeThickness: 0.015f,
                    fFlangeOuterRadius: fFlangeRadius,
                    nBoltHoles: 8,
                    fBoltHoleDiameter: 0.010f);

                // Step 8: Calculate mass
                float fFinalMass = CalculateMass(voxFinalNozzle);
                Console.WriteLine($"\n8. Final nozzle mass: {fFinalMass:F2} kg");

                // Step 9: Export
                Console.WriteLine("9. Ready for manufacturing export...");
                ExportToSTL(voxFinalNozzle, "RocketNozzle_WithCooling.stl");

                Console.WriteLine("\n✅ Nozzle with integrated cooling channels complete!");
                return voxFinalNozzle;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error: {ex.Message}");
                Console.WriteLine($"Stack trace: {ex.StackTrace}");
                throw;
            }
        }

        // Helper method to convert list to millimeters
        private static List<Vector3> ConvertToMillimetersList(List<Vector3> lstPoints)
        {
            List<Vector3> lstMM = new List<Vector3>();
            foreach (Vector3 vec in lstPoints)
            {
                lstMM.Add(new Vector3(vec.X * 1000f, vec.Y * 1000f, vec.Z * 1000f));
            }
            return lstMM;
        }

        #endregion
    }
}
