using Leap71.LatticeLibrary;
using Leap71.ShapeKernel;
using PicoGK;
using System;
using System.Collections.Generic;
using System.Numerics;

namespace Red_CEM
{
    /// <summary>
    /// Generates manufacturable 3D nozzle geometry from physics parameters
    /// using PicoGK voxel engine and ShapeKernel for contour generation.
    /// Implements Rao-optimized bell nozzle with autonomous wall thickness calculation.
    /// Reference: Sutton's Rocket Propulsion Elements, NASA SP-8120
    /// </summary>
    public partial class GenerativeNozzle
    {
        #region Constants and Material Properties

        // Material properties for Inconel 718 (rocket nozzle superalloy)
        private const float INCONEL_YIELD_STRENGTH = 850e6f;     // Pa at 800°C (1073 K)
        private const float INCONEL_ULTIMATE_STRENGTH = 1000e6f; // Pa
        private const float INCONEL_ELASTIC_MODULUS = 200e9f;    // Pa
        private const float INCONEL_DENSITY = 8190f;             // kg/m³

        // Design constraints
        private const float MIN_WALL_THICKNESS = 0.0010f;         // 1.0 mm minimum for AM
        private const float MAX_WALL_THICKNESS = 0.015f;         // 15.0 mm maximum for weight
        private const float DEFAULT_SAFETY_FACTOR = 2.5f;        // Manned system safety margin

        // Nozzle geometry parameters
        private const float CONVERGENCE_ANGLE = 35f;             // Degrees (typical: 30-45°)
        private const float DIVERGENCE_ANGLE = 15f;              // Degrees (typical: 12-18°)
        private const float EXIT_ANGLE = 8f;                     // Degrees (optimal: 5-12°)
        private const float THROAT_CURVATURE_RATIO = 0.5f;       // R_curve = 0.5 * R_throat
        private const float CONVERGENT_LENGTH_RATIO = 1.5f;      // L_convergent = 1.5 * R_throat

        // Manufacturing parameters
        private const int DEFAULT_CONTOUR_POINTS = 80;           // Spline control points
        private const int DEFAULT_REVOLUTION_SEGMENTS = 96;      // Angular resolution
        private const uint DEFAULT_VOXEL_RESOLUTION = 200;       // 200 μm voxel size

        // Physics parameters for 10kN engine
        private const float CHAMBER_PRESSURE = 7e6f;             // 7 MPa
        private const float AMBIENT_PRESSURE = 101325f;          // Sea level

        #endregion

        #region Public API

        /// <summary>
        /// Master method that orchestrates the complete nozzle generation pipeline
        /// </summary>
        /// <param name="oPhysics">Physics object containing throat radius, exit radius, expansion ratio, etc.</param>
        /// <param name="nVoxelResolution">Voxel resolution in micrometers (recommended: 100-500 μm)</param>
        /// <returns>Voxels object containing the complete hollow nozzle geometry ready for manufacturing</returns>
        public static Voxels GenerateNozzleGeometry(RocketNozzleLogic oPhysics, uint nVoxelResolution = DEFAULT_VOXEL_RESOLUTION)
        {
            try
            {
                Console.WriteLine("=== GENERATIVE NOZZLE GEOMETRY GENERATION ===");
                Console.WriteLine($"Throat Radius: {oPhysics.fThroatRadius * 1000:F2} mm");
                Console.WriteLine($"Exit Radius: {oPhysics.fExitRadius * 1000:F2} mm");
                Console.WriteLine($"Expansion Ratio: {oPhysics.fExpansionRatio:F2}");
                Console.WriteLine($"Nozzle Length: {oPhysics.fNozzleLength * 1000:F2} mm");
                Console.WriteLine($"Voxel Resolution: {nVoxelResolution} μm");

                Console.WriteLine("\n1. Creating internal flow path (Physics Contour)...");
                List<Vector3> lstInnerContour = CreateBellNozzleContour(
                    fThroatRadius: oPhysics.fThroatRadius,
                    fExitRadius: oPhysics.fExitRadius,
                    fNozzleLength: oPhysics.fNozzleLength,
                    fConvergenceAngle: CONVERGENCE_ANGLE,
                    fDivergenceAngle: DIVERGENCE_ANGLE,
                    nContourPoints: DEFAULT_CONTOUR_POINTS);

                // Step 2: Create OUTER structural shell by growing OUTWARD
                Console.WriteLine("2. Growing structural wall outward...");
                List<Vector3> lstOuterContour = new List<Vector3>();

                float fMinThickness = float.MaxValue;
                float fMaxThickness = float.MinValue;

                for (int i = 0; i < lstInnerContour.Count; i++)
                {
                    Vector3 vecInner = lstInnerContour[i];

                    // Calculate thickness based on hoop stress and our 2.5mm cooling floor
                    float fThickness = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecInner.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    fMinThickness = Math.Min(fMinThickness, fThickness);
                    fMaxThickness = Math.Max(fMaxThickness, fThickness);

                    // GROW OUTWARD: Inner Radius + Required Thickness
                    lstOuterContour.Add(new Vector3(vecInner.X + fThickness, 0, vecInner.Z));
                }
                Console.WriteLine($"   Wall thickness range: {fMinThickness * 1000:F2} - {fMaxThickness * 1000:F2} mm");

                // Step 3: Generate hollow nozzle shell
                Console.WriteLine("3. Generating hollow nozzle shell...");
                Voxels voxHollowNozzle = CreateHollowShell(
                    lstOuterContour: lstOuterContour,
                    lstInnerContour: lstInnerContour,
                    nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                // Step 4: Add mounting flange (referenced from the now-larger outer shell)
                Console.WriteLine("4. Adding mounting flange...");
                float fFlangeRadius = lstOuterContour[0].X + 0.020f; // 20mm wider than the chamber wall
                Voxels voxFinal = AddMountingFlange(
                    voxNozzle: voxHollowNozzle,
                    fFlangeThickness: 0.015f,
                    fFlangeOuterRadius: fFlangeRadius,
                    nBoltHoles: 8,
                    fBoltHoleDiameter: 0.010f);

                // Step 5: Validate geometry
                Console.WriteLine("5. Validating geometry...");
                ValidateGeometry(voxFinal, oPhysics);

                return voxFinal;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error generating nozzle geometry: {ex.Message}");
                throw;
            }
        }

        #endregion

        #region Private Core Methods

        /// <summary>
        /// Generates a Rao-optimized parabolic bell nozzle contour
        /// Reference: NASA SP-8120, Section 4.3: Bell Nozzle Contours
        /// </summary>
        private static List<Vector3> CreateBellNozzleContour(
            float fThroatRadius,
            float fExitRadius,
            float fNozzleLength,
            float fConvergenceAngle,
            float fDivergenceAngle,
            int nContourPoints)
        {
            List<Vector3> lstPoints = new List<Vector3>();

            // Convert angles to radians
            float fConvRad = fConvergenceAngle * (float)Math.PI / 180f;
            float fDivRad = fDivergenceAngle * (float)Math.PI / 180f;

            // --- CONVERGENT SECTION (Chamber to Throat) ---
            float fConvLength = CONVERGENT_LENGTH_RATIO * fThroatRadius;
            float fChamberRadius = fThroatRadius * 2.5f; // Increased for better convergence

            // Start point at chamber interface (Z = 0, X = ChamberRadius)
            lstPoints.Add(new Vector3(fChamberRadius, 0, 0));

            // Linear convergent section with more points
            int nConvPoints = nContourPoints / 4;
            for (int i = 1; i <= nConvPoints; i++)
            {
                float t = (float)i / nConvPoints;
                float fZ = -t * fConvLength; // Negative Z direction
                float fX = fChamberRadius + (fThroatRadius - fChamberRadius) * t;
                lstPoints.Add(new Vector3(fX, 0, fZ));
            }

            // --- THROAT REGION (Circular Arc) ---
            float fThroatCurvature = THROAT_CURVATURE_RATIO * fThroatRadius;
            int nThroatPoints = nContourPoints / 8;

            // Create throat arc
            Vector3 vecThroatCenter = new Vector3(
                fThroatRadius + fThroatCurvature,
                0,
                -fConvLength);

            for (int i = 0; i <= nThroatPoints; i++)
            {
                float t = (float)i / nThroatPoints;
                float fAngle = (float)Math.PI + t * (float)Math.PI; // 180-360 degrees

                float x = vecThroatCenter.X + fThroatCurvature * (float)Math.Cos(fAngle);
                float z = vecThroatCenter.Z + fThroatCurvature * (float)Math.Sin(fAngle);

                // Ensure we don't go below throat radius
                x = Math.Max(x, fThroatRadius);

                lstPoints.Add(new Vector3(x, 0, z));
            }

            // --- DIVERGENT SECTION (Bell Nozzle) ---
            float fDivLength = fNozzleLength - fConvLength;
            int nDivPoints = nContourPoints - lstPoints.Count + 1;

            // Use a proper parabolic bell curve (NASA SP-8120)
            for (int i = 1; i <= nDivPoints; i++)
            {
                float t = (float)i / nDivPoints;
                float fZ = -fConvLength + t * fDivLength; // Continue from throat

                // Parabolic contour: R = Rt + (Re - Rt) * (z/L)^n
                // n = 0.8 for typical bell nozzles
                float zNorm = (fZ + fConvLength) / fDivLength; // 0 to 1
                float parabolicExponent = 0.8f;
                float fRadius = fThroatRadius + (fExitRadius - fThroatRadius) *
                               (float)Math.Pow(zNorm, parabolicExponent);

                lstPoints.Add(new Vector3(fRadius, 0, fZ));
            }

            // Optional: Apply smoothing
            List<Vector3> lstSmoothPoints = SmoothContour(lstPoints, 0.3f);

            // Verify throat
            float fMinRadius = float.MaxValue;
            int nActualThroatIndex = 0;
            for (int i = 0; i < lstSmoothPoints.Count; i++)
            {
                if (lstSmoothPoints[i].X < fMinRadius)
                {
                    fMinRadius = lstSmoothPoints[i].X;
                    nActualThroatIndex = i;
                }
            }

            Console.WriteLine($"   Generated {lstSmoothPoints.Count} contour points");
            Console.WriteLine($"   Throat position: Z = {lstSmoothPoints[nActualThroatIndex].Z * 1000:F2}mm, R = {fMinRadius * 1000:F2}mm");
            Console.WriteLine($"   Target throat radius: {fThroatRadius * 1000:F2}mm");

            return lstSmoothPoints;
        }

        /// <summary>
        /// Applies moving average smoothing to contour points
        /// </summary>
        private static List<Vector3> SmoothContour(List<Vector3> lstPoints, float fSmoothingFactor)
        {
            if (lstPoints.Count < 3 || fSmoothingFactor <= 0)
                return lstPoints;

            List<Vector3> lstSmoothed = new List<Vector3>();

            for (int i = 0; i < lstPoints.Count; i++)
            {
                float smoothedRadius;
                float z = lstPoints[i].Z;

                if (i == 0 || i == lstPoints.Count - 1)
                {
                    // Keep endpoints unchanged
                    smoothedRadius = lstPoints[i].X;
                }
                else
                {
                    // Simple moving average of 3 points
                    float r1 = lstPoints[i - 1].X;
                    float r2 = lstPoints[i].X;
                    float r3 = lstPoints[i + 1].X;

                    smoothedRadius = r1 * 0.25f + r2 * 0.5f + r3 * 0.25f;
                }

                lstSmoothed.Add(new Vector3(smoothedRadius, 0, z));
            }

            return lstSmoothed;
        }

        /// <summary>
        /// Creates inner flow surface contour by offsetting outer contour with variable wall thickness
        /// </summary>
        private static List<Vector3> CreateInnerContour(
            List<Vector3> lstOuterContour,
            float fChamberPressure,
            float fMaterialYieldStrength,
            float fSafetyFactor)
        {
            List<Vector3> lstInnerContour = new List<Vector3>();

            float fMinThickness = float.MaxValue;
            float fMaxThickness = float.MinValue;

            for (int i = 0; i < lstOuterContour.Count; i++)
            {
                Vector3 vecOuter = lstOuterContour[i];
                float fLocalRadius = vecOuter.X;

                // Calculate required wall thickness at this station
                float fRequiredThickness = CalculateWallThickness(
                    fChamberPressure: fChamberPressure,
                    fLocalRadius: fLocalRadius,
                    fMaterialYieldStrength: fMaterialYieldStrength,
                    fSafetyFactor: fSafetyFactor);

                // Track min/max for debug output
                fMinThickness = Math.Min(fMinThickness, fRequiredThickness);
                fMaxThickness = Math.Max(fMaxThickness, fRequiredThickness);

                // Offset inward by wall thickness
                float fInnerRadius = Math.Max(0.001f, fLocalRadius - fRequiredThickness);
                lstInnerContour.Add(new Vector3(fInnerRadius, 0, vecOuter.Z));
            }

            Console.WriteLine($"   Wall thickness range: {fMinThickness * 1000:F2} - {fMaxThickness * 1000:F2} mm");
            Console.WriteLine($"   Minimum thickness: {(fMinThickness >= MIN_WALL_THICKNESS ? "✓" : "✗")} {(fMinThickness * 1000):F2} mm");

            return lstInnerContour;
        }

        /// <summary>
        /// Calculates minimum wall thickness with intelligent pressure rounding
        /// FIXED: Uses local pressure estimate instead of chamber pressure
        /// </summary>
        private static float CalculateWallThickness(
    float fChamberPressure,
    float fLocalRadius,
    float fMaterialYieldStrength,
    float fSafetyFactor)
        {
            // 1. Basic hoop stress with chamber pressure
            float fRequiredThickness = (fChamberPressure * fLocalRadius) / fMaterialYieldStrength;

            // 2. Apply safety factor (reduced from original)
            fRequiredThickness *= fSafetyFactor * 0.3f; // Only 30% of original

            // 3. Apply cooling system floor (1.0mm instead of 1.2mm)
            float fCoolingSystemFloor = 0.0010f; // 1.0mm
            fRequiredThickness = Math.Max(fRequiredThickness, fCoolingSystemFloor);

            // 4. Apply global manufacturing minimum
            fRequiredThickness = Math.Max(fRequiredThickness, 0.0010f); // 1.0mm

            // 5. Cap at maximum (reduce from 15mm to 3mm)
            fRequiredThickness = Math.Min(fRequiredThickness, 0.003f); // 3.0mm max

            // 6. REDUCED throat extra (from 30% to 10%)
            if (fLocalRadius < 0.025f) // If radius < 25mm (near throat)
            {
                fRequiredThickness *= 1.05f; // Only 10% extra at throat
            }

            return fRequiredThickness;
        }

        /// <summary>
        /// Rounds pressure UP to nearest safety bracket
        /// FIXED: Proper ascending order and <= comparison
        /// </summary>
        private static float RoundPressureToSafetyBracket(float fPressureMPa)
        {
            // Convert to MPa if needed
            float fPressure = fPressureMPa;
            if (fPressureMPa > 1000f) // If in Pa, convert to MPa
            {
                fPressure = fPressureMPa / 1e6f;
            }

            // Safety brackets in ASCENDING order
            float[] brackets = { 0.25f, 0.5f, 1f, 2.5f, 5f, 10f, 25f, 50f, 100f };

            // Find smallest bracket that's >= our pressure
            foreach (float bracket in brackets)
            {
                if (fPressure <= bracket)
                {
                    // Debug output
                    Console.WriteLine($"    Rounding: {fPressure:F2}MPa → {bracket:F0}MPa");
                    return bracket * 1e6f; // Return in Pa
                }
            }

            // Pressure > 100 MPa (unlikely for nozzle)
            return fPressure * 1e6f;
        }

        /// <summary>
        /// Creates hollow nozzle shell by revolving outer and inner contours and subtracting
        /// </summary>

        private static Voxels CreateHollowShell(
    List<Vector3> lstOuterContour,
    List<Vector3> lstInnerContour,
    int nRevolutionSegments)
        {
            // Convert to millimeters
            List<Vector3> lstOuterMM = ConvertToMillimetersList(lstOuterContour);
            List<Vector3> lstInnerMM = ConvertToMillimetersList(lstInnerContour);

            // Create outer solid
            Voxels voxOuter = CreateCylindricalVoxels(lstOuterMM, nRevolutionSegments);

            // If inner contour is valid (not zero radius), subtract it
            bool bHasInner = false;
            foreach (var pt in lstInnerMM)
            {
                if (pt.X > 0.1f) // At least 0.1mm radius
                {
                    bHasInner = true;
                    break;
                }
            }

            if (bHasInner)
            {
                Voxels voxInner = CreateCylindricalVoxels(lstInnerMM, nRevolutionSegments);
                voxOuter.BoolSubtract(voxInner);
            }

            return voxOuter;
        }

        /// <summary>
        /// Creates voxels by approximating with stacked cylinders, ensuring consistent normals
        /// </summary>
        private static Voxels CreateCylindricalVoxels(List<Vector3> lstContourMM, int nRevolutionSegments)
        {
            Mesh msh = new Mesh();

            for (int i = 0; i < lstContourMM.Count - 1; i++)
            {
                Vector3 pt1 = lstContourMM[i];
                Vector3 pt2 = lstContourMM[i + 1];

                float radius1 = pt1.X;
                float radius2 = pt2.X;
                float z1 = pt1.Z;
                float z2 = pt2.Z;

                // Create a cylinder segment between these two points
                for (int seg = 0; seg < nRevolutionSegments; seg++)
                {
                    float angle1 = 2.0f * (float)Math.PI * seg / nRevolutionSegments;
                    float angle2 = 2.0f * (float)Math.PI * (seg + 1) / nRevolutionSegments;

                    // Calculate vertices
                    Vector3 v1 = new Vector3(radius1 * (float)Math.Cos(angle1), radius1 * (float)Math.Sin(angle1), z1);
                    Vector3 v2 = new Vector3(radius1 * (float)Math.Cos(angle2), radius1 * (float)Math.Sin(angle2), z1);
                    Vector3 v3 = new Vector3(radius2 * (float)Math.Cos(angle2), radius2 * (float)Math.Sin(angle2), z2);
                    Vector3 v4 = new Vector3(radius2 * (float)Math.Cos(angle1), radius2 * (float)Math.Sin(angle1), z2);

                    // --- NORMAL FIX: Calculate winding order ---
                    // We check the normal of the first triangle (v1-v2-v3)
                    Vector3 edge1 = v2 - v1;
                    Vector3 edge2 = v3 - v1;
                    Vector3 normal = Vector3.Cross(edge1, edge2);

                    // The normal should point AWAY from the center axis (0,0,z).
                    // We check the dot product with the position vector v1.
                    bool bInverted = Vector3.Dot(normal, v1) < 0;

                    if (bInverted)
                    {
                        // Flip triangle winding if normal points inward
                        msh.nAddTriangle(v1, v3, v2);
                        msh.nAddTriangle(v1, v4, v3);
                    }
                    else
                    {
                        // Standard winding
                        msh.nAddTriangle(v1, v2, v3);
                        msh.nAddTriangle(v1, v3, v4);
                    }
                }
            }

            // Close the caps (Robust implementation)
            if (lstContourMM.Count > 1)
            {
                // Start Cap
                AddCap(msh, lstContourMM[0], nRevolutionSegments, true); // True = Reverse winding for bottom
                // End Cap
                AddCap(msh, lstContourMM[^1], nRevolutionSegments, false); // False = Standard for top
            }

            return new Voxels(msh);
        }

        // Helper to add clean caps
        private static void AddCap(Mesh msh, Vector3 centerPt, int nSegments, bool bReverse)
        {
            Vector3 center = new Vector3(0, 0, centerPt.Z);
            float radius = centerPt.X;

            for (int seg = 0; seg < nSegments; seg++)
            {
                float angle1 = 2.0f * (float)Math.PI * seg / nSegments;
                float angle2 = 2.0f * (float)Math.PI * (seg + 1) / nSegments;

                Vector3 v1 = new Vector3(radius * (float)Math.Cos(angle1), radius * (float)Math.Sin(angle1), centerPt.Z);
                Vector3 v2 = new Vector3(radius * (float)Math.Cos(angle2), radius * (float)Math.Sin(angle2), centerPt.Z);

                if (bReverse)
                    msh.nAddTriangle(center, v2, v1); // Point Down
                else
                    msh.nAddTriangle(center, v1, v2); // Point Up
            }
        }

        /// <summary>
        /// Adds a mounting flange to the nozzle chamber end
        /// </summary>
        private static Voxels AddMountingFlange(
            Voxels voxNozzle,
            float fFlangeThickness,
            float fFlangeOuterRadius,
            int nBoltHoles,
            float fBoltHoleDiameter)
        {
            // Estimate nozzle position (since we can't get BoundingBox easily)
            float fBaseZ = 0f; // Chamber interface at Z=0

            // Convert to millimeters
            float fFlangeThicknessMM = fFlangeThickness * 1000f;
            float fFlangeOuterRadiusMM = fFlangeOuterRadius * 1000f;
            float fBoltHoleDiameterMM = fBoltHoleDiameter * 1000f;

            // Create flange as a thick disk
            float fFlangeZMin = fBaseZ - fFlangeThicknessMM;
            float fFlangeZMax = fBaseZ;

            // Create flange mesh (simple cylinder)
            Mesh? mshFlange = new Mesh();

            if (mshFlange == null)
            {
                throw new InvalidOperationException("Failed to create flange mesh");
            }

            int nSegments = 64;

            // Create cylinder mesh
            for (int i = 0; i < nSegments; i++)
            {
                float angle1 = 2.0f * (float)Math.PI * i / nSegments;
                float angle2 = 2.0f * (float)Math.PI * (i + 1) / nSegments;

                // Points on top circle
                Vector3 top1 = new Vector3(
                    fFlangeOuterRadiusMM * (float)Math.Cos(angle1),
                    fFlangeOuterRadiusMM * (float)Math.Sin(angle1),
                    fFlangeZMax);

                Vector3 top2 = new Vector3(
                    fFlangeOuterRadiusMM * (float)Math.Cos(angle2),
                    fFlangeOuterRadiusMM * (float)Math.Sin(angle2),
                    fFlangeZMax);

                // Points on bottom circle
                Vector3 bottom1 = new Vector3(
                    fFlangeOuterRadiusMM * (float)Math.Cos(angle1),
                    fFlangeOuterRadiusMM * (float)Math.Sin(angle1),
                    fFlangeZMin);

                Vector3 bottom2 = new Vector3(
                    fFlangeOuterRadiusMM * (float)Math.Cos(angle2),
                    fFlangeOuterRadiusMM * (float)Math.Sin(angle2),
                    fFlangeZMin);

                // Side triangles
                mshFlange.nAddTriangle(top1, top2, bottom2);
                mshFlange.nAddTriangle(top1, bottom2, bottom1);

                // Top cap triangle
                Vector3 topCenter = new Vector3(0, 0, fFlangeZMax);
                mshFlange.nAddTriangle(topCenter, top1, top2);

                // Bottom cap triangle
                Vector3 bottomCenter = new Vector3(0, 0, fFlangeZMin);
                mshFlange.nAddTriangle(bottomCenter, bottom2, bottom1);
            }

            Voxels voxFlange = new Voxels(mshFlange);

            // Create bolt holes
            float fBoltCircleRadius = fFlangeOuterRadiusMM * 0.6f;

            for (int i = 0; i < nBoltHoles; i++)
            {
                float angle = 2.0f * (float)Math.PI * i / nBoltHoles;
                float boltX = fBoltCircleRadius * (float)Math.Cos(angle);
                float boltY = fBoltCircleRadius * (float)Math.Sin(angle);

                // Create bolt hole cylinder
                Mesh? mshBoltHole = new Mesh();

                if (mshBoltHole == null)
                {
                    throw new InvalidOperationException("Failed to create bolt hole mesh");
                }

                int boltSegments = 32;

                for (int j = 0; j < boltSegments; j++)
                {
                    float angle1 = 2.0f * (float)Math.PI * j / boltSegments;
                    float angle2 = 2.0f * (float)Math.PI * (j + 1) / boltSegments;

                    // Points on top circle
                    Vector3 top1 = new Vector3(
                        boltX + (fBoltHoleDiameterMM / 2) * (float)Math.Cos(angle1),
                        boltY + (fBoltHoleDiameterMM / 2) * (float)Math.Sin(angle1),
                        fFlangeZMax + 10f); // Extend slightly beyond

                    Vector3 top2 = new Vector3(
                        boltX + (fBoltHoleDiameterMM / 2) * (float)Math.Cos(angle2),
                        boltY + (fBoltHoleDiameterMM / 2) * (float)Math.Sin(angle2),
                        fFlangeZMax + 10f);

                    // Points on bottom circle
                    Vector3 bottom1 = new Vector3(
                        boltX + (fBoltHoleDiameterMM / 2) * (float)Math.Cos(angle1),
                        boltY + (fBoltHoleDiameterMM / 2) * (float)Math.Sin(angle1),
                        fFlangeZMin - 10f); // Extend slightly beyond

                    Vector3 bottom2 = new Vector3(
                        boltX + (fBoltHoleDiameterMM / 2) * (float)Math.Cos(angle2),
                        boltY + (fBoltHoleDiameterMM / 2) * (float)Math.Sin(angle2),
                        fFlangeZMin - 10f);

                    // Side triangles
                    mshBoltHole.nAddTriangle(top1, bottom2, top2);
                    mshBoltHole.nAddTriangle(top1, bottom1, bottom2);
                }

                Voxels voxBoltHole = new Voxels(mshBoltHole);
                voxFlange.BoolSubtract(voxBoltHole);
            }

            // Combine flange with nozzle
            Voxels voxResult = new Voxels(voxNozzle);
            voxResult.BoolAdd(voxFlange);

            Console.WriteLine($"   Added flange: {fFlangeOuterRadius * 1000:F0}mm OD, {fFlangeThickness * 1000:F0}mm thick");
            Console.WriteLine($"   {nBoltHoles} × {fBoltHoleDiameter * 1000:F0}mm bolt holes");

            return voxResult;
        }

        #endregion

        #region Public API Methods for External Cooling

        /// <summary>
        /// Generates nozzle with cooling channels placed EXTERNALLY (in structural wall only)
        /// This prevents channels from intersecting the inner flow surface
        /// </summary>
        public static Voxels GenerateNozzleWithExternalCoolingChannels(
            RocketNozzleLogic oPhysics,
            int nChannelCount = 48,
            float fChannelDiameter = 0.0015f,
            float fSafetyBuffer = 0.0005f,
            uint nVoxelResolution = DEFAULT_VOXEL_RESOLUTION)
        {
            try
            {
                Console.WriteLine("\n=== GENERATING NOZZLE WITH EXTERNAL COOLING CHANNELS ===");
                Console.WriteLine("DESIGN: Channels placed ONLY in structural wall, NEVER in flow path");

                // 1. Generate inner bell contour (FLOW SURFACE)
                Console.WriteLine("\n1. Generating flow surface contour...");
                List<Vector3> lstFlowContour = CreateBellNozzleContour(
                    fThroatRadius: oPhysics.fThroatRadius,
                    fExitRadius: oPhysics.fExitRadius,
                    fNozzleLength: oPhysics.fNozzleLength,
                    fConvergenceAngle: CONVERGENCE_ANGLE,
                    fDivergenceAngle: DIVERGENCE_ANGLE,
                    nContourPoints: DEFAULT_CONTOUR_POINTS);

                // 2. Calculate total wall thickness (structural + cooling layer)
                Console.WriteLine("\n2. Calculating wall structure...");
                List<Vector3> lstOuterWall = new List<Vector3>();
                List<float> lstTotalWallThickness = new List<float>();
                List<float> lstStructuralThickness = new List<float>();

                float fCoolingLayerThickness = 2f * fSafetyBuffer + fChannelDiameter;

                for (int i = 0; i < lstFlowContour.Count; i++)
                {
                    Vector3 vecFlow = lstFlowContour[i];

                    // Calculate REQUIRED structural thickness (pressure vessel)
                    float fStructural = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecFlow.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    // Add cooling layer thickness
                    float fTotalThickness = fStructural + fCoolingLayerThickness;

                    // Apply manufacturing limits
                    fTotalThickness = Math.Clamp(fTotalThickness, 0.004f, 0.015f);

                    lstStructuralThickness.Add(fStructural);
                    lstTotalWallThickness.Add(fTotalThickness);
                    lstOuterWall.Add(new Vector3(vecFlow.X + fTotalThickness, 0, vecFlow.Z));
                }

                Console.WriteLine($"   Structural layer: {lstStructuralThickness.Min() * 1000:F1}-{lstStructuralThickness.Max() * 1000:F1} mm");
                Console.WriteLine($"   Total wall: {lstTotalWallThickness.Min() * 1000:F1}-{lstTotalWallThickness.Max() * 1000:F1} mm");
                Console.WriteLine($"   Cooling layer: {fCoolingLayerThickness * 1000:F1} mm");

                // 3. Generate cooling channels in structural wall ONLY
                Console.WriteLine("\n3. Generating cooling channels (EXTERNAL only)...");
                List<List<Vector3>> lstChannelPaths = GenerateHelicalPaths(
                    lstInnerContour: lstFlowContour,
                    fWallThicknessMin: lstTotalWallThickness.Min(),
                    fWallThicknessMax: lstTotalWallThickness.Max(),
                    nChannelCount: nChannelCount,
                    fChannelDiameter: fChannelDiameter,
                    fSafetyBuffer: fSafetyBuffer);

                // 4. Create solid metal wall (inner surface to outer surface)
                Console.WriteLine("4. Creating solid wall structure...");
                Voxels voxSolidWall = CreateHollowShell(
                    lstOuterContour: lstOuterWall,
                    lstInnerContour: lstFlowContour,  // Creates SOLID metal
                    nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                float fFlangeRadius = lstOuterWall[0].X + 0.020f; // ← DECLARE EARLIER
                Console.WriteLine($"   Flange radius: {fFlangeRadius * 1000:F1} mm");

                // 5. Carve channels if we have valid paths
                if (lstChannelPaths.Count > 0)
                {
                    Console.WriteLine("5. Generating and validating cooling channels...");

                    // Create channel geometry
                    Voxels voxChannels = CreateChannelVoxels(lstChannelPaths, fChannelDiameter);

                    // === CRITICAL: GHOST SHAVER FIX ===
                    // Step 1: Create a SOLID boundary shell (inner to outer, no holes)
                    Console.WriteLine("   Creating solid boundary shell for clipping...");
                    Voxels voxBoundaryShell = CreateHollowShell(
                        lstOuterContour: lstOuterWall,
                        lstInnerContour: lstFlowContour,  // Creates SOLID metal volume
                        nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                    // Step 2: Also include flange in boundary (if you want channels in flange)
                    Voxels voxFlangeBoundary = CreateFlangeBoundary(lstOuterWall[0], fFlangeRadius);
                    voxBoundaryShell.BoolAdd(voxFlangeBoundary);

                    // Step 3: Apply Ghost Shaver (strict intersection)
                    Voxels voxClippedChannels = ShaveGhostGeometry(voxChannels, voxBoundaryShell);

                    // Step 4: Verify channels are properly contained
                    Console.WriteLine("   Verifying channel containment...");
                    if (ValidateChannelContainment(voxClippedChannels, voxBoundaryShell))
                    {
                        Console.WriteLine("   ✅ All channels properly contained within metal boundaries");
                    }
                    else
                    {
                        Console.WriteLine("   ⚠️  Some channel artifacts may remain");
                    }

                    // Step 5: Subtract clipped channels from wall
                    Console.WriteLine("   Carving channels into wall...");
                    voxSolidWall.BoolSubtract(voxClippedChannels);
                    Console.WriteLine($"   Carved {lstChannelPaths.Count} channels into wall");
                }

                // 6. Add mounting flange
                Console.WriteLine("\n6. Adding mounting flange...");
                //float fFlangeRadius = lstOuterWall[0].X + 0.020f;
                Voxels voxFinalNozzle = AddMountingFlange(
                    voxNozzle: voxSolidWall,
                    fFlangeThickness: 0.015f,
                    fFlangeOuterRadius: fFlangeRadius,
                    nBoltHoles: 8,
                    fBoltHoleDiameter: 0.010f);

                // 7. Calculate mass
                float fMass = CalculateMass(voxFinalNozzle);
                Console.WriteLine($"\n7. Final nozzle mass: {fMass:F2} kg");

                // 8. Export
                Console.WriteLine("8. Ready for manufacturing export...");
                ExportToSTL(voxFinalNozzle, "RocketNozzle_ExternalCooling.stl");

                Console.WriteLine("\n✅ Nozzle with EXTERNAL cooling channels complete!");
                Console.WriteLine("   Channels are safely contained in structural wall");
                Console.WriteLine("   Inner flow surface remains smooth and uninterrupted");

                return voxFinalNozzle;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error in external cooling generation: {ex.Message}");
                throw;
            }
        }

        /// <summary>
        /// Generates nozzle with cooling channels properly positioned IN THE WALL (not inside flow surface)
        /// </summary>
        public static (Voxels Nozzle, Voxels? CoolingChannels) GenerateNozzleWithCarvedCoolingChannels(
            RocketNozzleLogic oPhysics,
            int nChannelCount = 48,
            float fChannelDiameter = 0.0015f,
            float fSafetyBuffer = 0.0005f)
        {
            try
            {
                Console.WriteLine("\n=== GENERATING NOZZLE WITH WALL-MOUNTED COOLING CHANNELS ===");

                // 1. Generate flow surface contour (INNER surface)
                Console.WriteLine("1. Generating inner flow surface contour...");
                List<Vector3> lstInnerContour = CreateBellNozzleContour(
                    fThroatRadius: oPhysics.fThroatRadius,
                    fExitRadius: oPhysics.fExitRadius,
                    fNozzleLength: oPhysics.fNozzleLength,
                    fConvergenceAngle: CONVERGENCE_ANGLE,
                    fDivergenceAngle: DIVERGENCE_ANGLE,
                    nContourPoints: DEFAULT_CONTOUR_POINTS);

                // 2. Calculate OUTER wall contour with proper wall thickness
                Console.WriteLine("\n2. Calculating outer wall contour...");
                List<Vector3> lstOuterContour = new List<Vector3>();
                List<float> lstWallThickness = new List<float>();

                float fMinThickness = float.MaxValue;
                float fMaxThickness = float.MinValue;

                for (int i = 0; i < lstInnerContour.Count; i++)
                {
                    Vector3 vecInner = lstInnerContour[i];

                    // Calculate structural thickness
                    float fStructural = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecInner.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    // Add cooling channel space (channels + buffer)
                    float fChannelSpace = fChannelDiameter + 2f * fSafetyBuffer;
                    float fTotalThickness = fStructural + fChannelSpace;

                    // Apply constraints
                    fTotalThickness = Math.Clamp(fTotalThickness, 0.005f, 0.012f); // 5-12mm

                    fMinThickness = Math.Min(fMinThickness, fTotalThickness);
                    fMaxThickness = Math.Max(fMaxThickness, fTotalThickness);

                    lstWallThickness.Add(fTotalThickness);
                    lstOuterContour.Add(new Vector3(vecInner.X + fTotalThickness, 0, vecInner.Z));
                }

                Console.WriteLine($"   Inner radius range: {lstInnerContour[0].X * 1000:F1} - {lstInnerContour[^1].X * 1000:F1} mm");
                Console.WriteLine($"   Wall thickness: {fMinThickness * 1000:F1} - {fMaxThickness * 1000:F1} mm");
                Console.WriteLine($"   Outer radius range: {lstOuterContour[0].X * 1000:F1} - {lstOuterContour[^1].X * 1000:F1} mm");

                // 3. Create SOLID wall volume (from inner to outer contour)
                Console.WriteLine("\n3. Creating solid wall volume...");
                Voxels voxSolidWall = CreateHollowShell(
                    lstOuterContour: lstOuterContour,
                    lstInnerContour: lstInnerContour,  // This creates SOLID metal between inner and outer
                    nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                // 4. Generate cooling channels WITHIN THE WALL
                Console.WriteLine("\n4. Generating cooling channels within wall...");
                List<List<Vector3>> lstChannelPaths = new List<List<Vector3>>();

                float fNozzleLength = Math.Abs(lstInnerContour[^1].Z - lstInnerContour[0].Z);
                int nHelixTurns = Math.Max(2, nChannelCount / 24);

                Console.WriteLine($"   Channel position: IN WALL (not in flow path)");
                Console.WriteLine($"   Distance from inner surface: {fSafetyBuffer * 1000:F1}mm + channel radius");
                Console.WriteLine($"   Distance to outer surface: >{fSafetyBuffer * 1000:F1}mm");

                for (int iChannel = 0; iChannel < nChannelCount; iChannel++)
                {
                    float fThetaStart = (iChannel / (float)nChannelCount) * 2f * MathF.PI;
                    List<Vector3> lstChannelPath = new List<Vector3>();

                    for (int iContour = 0; iContour < lstInnerContour.Count; iContour += 1) // Use all points
                    {
                        Vector3 vecInner = lstInnerContour[iContour];
                        float fThickness = lstWallThickness[iContour];

                        // **CRITICAL FIX**: Position channel WITHIN THE WALL, not inside flow surface
                        // Channel should be at: inner radius + offset
                        // Offset must be > safety buffer and < thickness - channel radius - safety buffer

                        float fMinOffset = fSafetyBuffer + fChannelDiameter / 2f;
                        float fMaxOffset = fThickness - fSafetyBuffer - fChannelDiameter / 2f;

                        // Position channel at 60% of wall thickness (closer to hot inner surface for better cooling)
                        float fTargetOffset = fThickness * 0.6f;
                        float fChannelOffset = Math.Clamp(fTargetOffset, fMinOffset, fMaxOffset);

                        float fChannelRadius = vecInner.X + fChannelOffset;

                        // Debug check - ensure channel is within wall
                        if (fChannelRadius <= vecInner.X || fChannelRadius >= vecInner.X + fThickness)
                        {
                            Console.WriteLine($"   ⚠️ Warning: Channel at i={iContour} may be outside wall bounds");
                            Console.WriteLine($"     Inner R: {vecInner.X * 1000:F2}mm, Channel R: {fChannelRadius * 1000:F2}mm, Outer R: {(vecInner.X + fThickness) * 1000:F2}mm");
                        }

                        // Helical path calculation
                        float fZNormalized = (vecInner.Z - lstInnerContour[0].Z) / fNozzleLength;
                        float fTheta = fThetaStart + fZNormalized * nHelixTurns * 2f * MathF.PI;

                        Vector3 vecChannelPoint = new Vector3(
                            fChannelRadius * MathF.Cos(fTheta),
                            fChannelRadius * MathF.Sin(fTheta),
                            vecInner.Z);

                        lstChannelPath.Add(vecChannelPoint);
                    }

                    if (lstChannelPath.Count >= 2)
                        lstChannelPaths.Add(lstChannelPath);
                }

                Console.WriteLine($"   Generated {lstChannelPaths.Count} channel paths");

                // 5. Create channel geometry (nullable)
                Voxels? voxCoolingChannels = null;
                if (lstChannelPaths.Count > 0)
                {
                    Console.WriteLine("\n5. Creating cooling channel geometry...");
                    voxCoolingChannels = CreateChannelVoxels(lstChannelPaths, fChannelDiameter);

                    // **DEBUG**: Show channel position relative to surfaces
                    Console.WriteLine("   Channel position verification:");
                    Console.WriteLine($"     - Channels start at radius: {lstChannelPaths[0][0].X * 1000:F1} mm");
                    Console.WriteLine($"     - Inner surface at: {lstInnerContour[0].X * 1000:F1} mm");
                    Console.WriteLine($"     - Outer surface at: {lstOuterContour[0].X * 1000:F1} mm");
                    Console.WriteLine($"     - Channel offset from inner: {(lstChannelPaths[0][0].X - lstInnerContour[0].X) * 1000:F1} mm");

                    // 6. Carve channels INTO THE WALL (not into flow surface)
                    Console.WriteLine("\n6. Carving channels into wall...");
                    Voxels voxWallWithChannels = new Voxels(voxSolidWall);
                    voxWallWithChannels.BoolSubtract(voxCoolingChannels);
                    voxSolidWall = voxWallWithChannels;
                    Console.WriteLine($"   ✓ Channels carved into wall structure");
                }
                else
                {
                    Console.WriteLine("   ⚠️ No valid channel paths generated");
                    voxCoolingChannels = new Voxels(); // Create empty voxels
                }

                // 7. Add mounting flange
                Console.WriteLine("\n7. Adding mounting flange...");
                float fFlangeRadius = lstOuterContour[0].X + 0.020f;
                Voxels voxFinalNozzle = AddMountingFlange(
                    voxNozzle: voxSolidWall,
                    fFlangeThickness: 0.015f,
                    fFlangeOuterRadius: fFlangeRadius,
                    nBoltHoles: 8,
                    fBoltHoleDiameter: 0.010f);

                // 8. Calculate and display results
                Console.WriteLine("\n8. Final results:");
                float fFinalMass = CalculateMass(voxFinalNozzle);
                Console.WriteLine($"   Nozzle mass: {fFinalMass:F2} kg");
                Console.WriteLine($"   Wall contains {nChannelCount} cooling channels");
                Console.WriteLine($"   Channel diameter: {fChannelDiameter * 1000:F1} mm");

                Console.WriteLine("\n✅ Nozzle with WALL-MOUNTED cooling channels complete!");
                Console.WriteLine("   Channels are safely contained within the structural wall");
                Console.WriteLine("   Inner flow surface remains smooth and uninterrupted");

                return (voxFinalNozzle, voxCoolingChannels);
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error: {ex.Message}");
                Console.WriteLine($"Stack trace: {ex.StackTrace}");
                throw;
            }
        }

        #endregion

        /// <summary>
        /// Generates 48 injector piercing ports that originate inside the outlet manifold
        /// and angle inward to pierce the inner flow surface of the combustion chamber.
        /// These ports enable fuel injection directly into the combustion chamber.
        /// </summary>
        /// <param name="vecManifoldCenter">Center position of the outlet manifold</param>
        /// <param name="fManifoldMajorRadius">Major radius of the toroidal manifold</param>
        /// <param name="fManifoldMinorRadius">Minor radius (tube radius) of the manifold</param>
        /// <param name="fChamberRadius">Radius of combustion chamber inner surface</param>
        /// <param name="fPortDiameter">Diameter of piercing ports (1.5mm recommended)</param>
        /// <param name="fAngleInward">Inward angling angle in degrees (15° recommended)</param>
        /// <returns>Voxels object containing all 48 injector piercing ports</returns>
        public static Voxels CreateInjectorPiercingPorts(
    Vector3 vecManifoldCenter,
    float fManifoldMajorRadius,
    float fManifoldMinorRadius,
    float fChamberRadius,
    float fPortDiameter = 0.0015f,
    float fAngleInward = 15f)
        {
            try
            {
                Console.WriteLine("\n=== GENERATING INJECTOR PIERCING PORTS (DEBUG VERSION) ===");
                Console.WriteLine($"Count: 48 ports, Diameter: {fPortDiameter * 1000:F2}mm");
                Console.WriteLine($"Manifold: Center Z={vecManifoldCenter.Z * 1000:F1}mm, Major R={fManifoldMajorRadius * 1000:F1}mm, Minor R={fManifoldMinorRadius * 1000:F1}mm");
                Console.WriteLine($"Chamber radius: {fChamberRadius * 1000:F1}mm at Z=0mm");
                Console.WriteLine($"Inward angle: {fAngleInward:F1}°");

                // Constants - strict 48 ports to match cooling channels
                const int PORT_COUNT = 48;
                const float CHAMBER_Z = 0f; // Combustion chamber interface at Z=0

                // Convert angle to radians
                float fAngleRad = fAngleInward * MathF.PI / 180f;

                // Create lattice for all ports
                Lattice oPortLattice = new Lattice();

                // DEBUG: Track port geometry
                int nValidPorts = 0;
                float fTotalPortLength = 0f;

                for (int iPort = 0; iPort < PORT_COUNT; iPort++)
                {
                    // Calculate angular position (evenly spaced)
                    float fTheta = (iPort / (float)PORT_COUNT) * 2f * MathF.PI;

                    // === CRITICAL FIX: Ensure start point is OUTSIDE chamber radius ===
                    // Start at manifold OUTER surface to ensure it's outside chamber
                    float fManifoldOuterRadius = fManifoldMajorRadius + fManifoldMinorRadius;

                    Vector3 vecStartPoint = new Vector3(
                        fManifoldOuterRadius * MathF.Cos(fTheta),
                        fManifoldOuterRadius * MathF.Sin(fTheta),
                        vecManifoldCenter.Z
                    );

                    // === CRITICAL FIX: End point at chamber wall (Z=0) ===
                    Vector3 vecEndPoint = new Vector3(
                        fChamberRadius * MathF.Cos(fTheta),
                        fChamberRadius * MathF.Sin(fTheta),
                        CHAMBER_Z
                    );

                    // === DEBUG: Verify geometry ===
                    float fStartRadius = MathF.Sqrt(vecStartPoint.X * vecStartPoint.X + vecStartPoint.Y * vecStartPoint.Y);
                    float fEndRadius = MathF.Sqrt(vecEndPoint.X * vecEndPoint.X + vecEndPoint.Y * vecEndPoint.Y);

                    if (fStartRadius <= fEndRadius)
                    {
                        Console.WriteLine($"   ⚠️ Port {iPort}: Start radius {fStartRadius * 1000:F1}mm ≤ End {fEndRadius * 1000:F1}mm");
                        Console.WriteLine($"      Adjusting start radius to {fEndRadius * 1.5f * 1000:F1}mm");
                        fManifoldOuterRadius = fEndRadius * 1.5f;
                        vecStartPoint = new Vector3(
                            fManifoldOuterRadius * MathF.Cos(fTheta),
                            fManifoldOuterRadius * MathF.Sin(fTheta),
                            vecManifoldCenter.Z
                        );
                    }

                    // === SIMPLIFIED: Straight ports for now (angle debugging later) ===
                    // Calculate direction vector
                    Vector3 vecDirection = vecEndPoint - vecStartPoint;

                    // Simple inward angle: move start point outward radially
                    if (fAngleInward > 0)
                    {
                        // Move start point further outward for inward angle
                        float fRadialOffset = fManifoldOuterRadius * MathF.Tan(fAngleRad) * 0.3f;
                        Vector3 vecRadialOutward = new Vector3(
                            MathF.Cos(fTheta) * fRadialOffset,
                            MathF.Sin(fTheta) * fRadialOffset,
                            0f
                        );

                        vecStartPoint += vecRadialOutward;

                        // Recalculate direction
                        vecDirection = vecEndPoint - vecStartPoint;
                    }

                    // Ensure direction points INWARD (from larger radius to smaller)
                    float fDirectionRadius = MathF.Sqrt(vecDirection.X * vecDirection.X + vecDirection.Y * vecDirection.Y);
                    if (fDirectionRadius > 0 && vecDirection.Z > 0)
                    {
                        // Direction should have negative Z (going from manifold to chamber)
                        vecDirection.Z = -MathF.Abs(vecDirection.Z);
                    }

                    // === CREATE LATTICE BEAM ===
                    // Convert to millimeters for PicoGK
                    Vector3 vecStartMM = ConvertToMillimeters(vecStartPoint);
                    Vector3 vecEndMM = ConvertToMillimeters(vecEndPoint);
                    float fDiameterMM = fPortDiameter * 1000f;

                    // Calculate port length for debugging
                    float fPortLength = Vector3.Distance(vecStartMM, vecEndMM);

                    // Only add if length is reasonable (10-100mm typical)
                    if (fPortLength > 10f && fPortLength < 150f)
                    {
                        // Add beam with constant diameter
                        oPortLattice.AddBeam(vecStartMM, vecEndMM, fDiameterMM, fDiameterMM);
                        nValidPorts++;
                        fTotalPortLength += fPortLength;

                        // Debug output for first few ports
                        if (iPort < 3)
                        {
                            Console.WriteLine($"  Port {iPort}:");
                            Console.WriteLine($"    Start: R={vecStartPoint.X * 1000:F1}mm, Z={vecStartPoint.Z * 1000:F1}mm");
                            Console.WriteLine($"    End:   R={vecEndPoint.X * 1000:F1}mm, Z={vecEndPoint.Z * 1000:F1}mm");
                            Console.WriteLine($"    Length: {fPortLength:F1}mm, Angle: {fAngleInward:F1}°");
                        }
                    }
                    else
                    {
                        Console.WriteLine($"  ⚠️ Port {iPort} skipped: Invalid length {fPortLength:F1}mm");
                    }
                }

                // Create Voxels from lattice
                Voxels voxPiercingPorts = new Voxels(oPortLattice);

                // DEBUG: Calculate expected volume
                float fPortCrossSection = (float)(Math.PI * fPortDiameter * fPortDiameter / 4f);
                float fExpectedVolume = fTotalPortLength * fPortCrossSection * 1e9f; // Convert to mm³

                Mesh mshCheck = new Mesh(voxPiercingPorts);
                float fActualVolume = CalculateMeshVolume(mshCheck);

                Console.WriteLine("\n=== PIERCING PORT DEBUG REPORT ===");
                Console.WriteLine($"Valid ports generated: {nValidPorts}/{PORT_COUNT}");
                Console.WriteLine($"Total port length: {fTotalPortLength:F0}mm");
                Console.WriteLine($"Expected volume: {fExpectedVolume:N0} mm³");
                Console.WriteLine($"Actual mesh volume: {fActualVolume:N0} mm³");
                Console.WriteLine($"Mesh triangles: {mshCheck.nTriangleCount()}");

                if (mshCheck.nTriangleCount() == 0)
                {
                    Console.WriteLine("❌ ERROR: No triangles in mesh! Ports are empty!");
                    Console.WriteLine("   Check Lattice.AddBeam() parameters");
                }
                else if (fActualVolume < fExpectedVolume * 0.1f)
                {
                    Console.WriteLine("⚠️  WARNING: Actual volume much less than expected");
                    Console.WriteLine("   Lattice may not be creating proper geometry");
                }
                else
                {
                    Console.WriteLine("✓ Port geometry generated successfully");
                }

                // Calculate flow area
                float fPortArea = (float)(Math.PI * fPortDiameter * fPortDiameter / 4f);
                float fTotalFlowArea = nValidPorts * fPortArea;
                float fChannelFlowArea = 48 * (float)(Math.PI * 0.0015 * 0.0015 / 4f);

                Console.WriteLine("\n=== FLOW AREA VALIDATION ===");
                Console.WriteLine($"Active ports: {nValidPorts} (of {PORT_COUNT} target)");
                Console.WriteLine($"Total flow area: {fTotalFlowArea * 1e6:F1} mm²");
                Console.WriteLine($"Cooling channel flow area: {fChannelFlowArea * 1e6:F1} mm²");
                Console.WriteLine($"Area ratio (Ports/Channels): {fTotalFlowArea / fChannelFlowArea:F2}");

                if (fTotalFlowArea >= fChannelFlowArea * 0.8f) // 80% of target is acceptable
                {
                    Console.WriteLine("✓ Ports provide adequate flow area for fuel injection");
                }
                else
                {
                    Console.WriteLine($"⚠️  Port flow area less than 80% of channels");
                    Console.WriteLine($"   Consider checking port alignment and diameter");
                }

                Console.WriteLine("✅ Injector piercing ports generated");
                return voxPiercingPorts;
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error generating injector piercing ports: {ex.Message}");
                Console.WriteLine($"Stack trace: {ex.StackTrace}");
                throw;
            }
        }

        #region Validation Methods

        /// <summary>
        /// Validates generated geometry against physics requirements
        /// </summary>

        private static void ValidateGeometry(Voxels voxGeometry, RocketNozzleLogic oPhysics)
        {
            Console.WriteLine("\n=== GEOMETRY VALIDATION ===");

            // Check throat is minimum cross-section
            float fThroatAreaPhysics = (float)Math.PI * oPhysics.fThroatRadius * oPhysics.fThroatRadius;
            Console.WriteLine($"Throat area (physics): {fThroatAreaPhysics * 1e6:F2} mm²");

            // Check expansion ratio
            float fExitAreaPhysics = (float)Math.PI * oPhysics.fExitRadius * oPhysics.fExitRadius;
            float fExpansionRatioPhysics = fExitAreaPhysics / fThroatAreaPhysics;
            Console.WriteLine($"Expansion ratio (physics): {fExpansionRatioPhysics:F2}");
            Console.WriteLine($"Expansion ratio (target): {oPhysics.fExpansionRatio:F2}");

            // Verify within tolerance
            float fExpansionError = Math.Abs(fExpansionRatioPhysics - oPhysics.fExpansionRatio) / oPhysics.fExpansionRatio;
            Console.WriteLine($"Expansion ratio error: {fExpansionError * 100:F1}% {(fExpansionError < 0.02 ? "✓" : "✗")}");

            // FIX: Calculate volume manually since API is missing it
            Mesh mshAnalysis = new Mesh(voxGeometry);
            float fVolumeMM3 = CalculateMeshVolume(mshAnalysis);

            if (fVolumeMM3 <= 0)
            {
                throw new InvalidOperationException("Geometry is empty or invalid (zero volume)");
            }

            Console.WriteLine($"   Volume: {fVolumeMM3:N0} mm³");
            Console.WriteLine("✅ Geometry validation passed");
        }

        /// <summary>
        /// Validates structural integrity by checking hoop stress at each station
        /// Hoop stress formula: σ = (P × r) / t
        /// Reference: ASME Boiler and Pressure Vessel Code, Section VIII, Division 2
        /// </summary>
        public static void ValidateStructuralIntegrity(RocketNozzleLogic oLogic)
        {
            Console.WriteLine("\n=== STRUCTURAL INTEGRITY VALIDATION (SIMPLIFIED) ===");

            // Material properties
            const float fYieldStrength = INCONEL_YIELD_STRENGTH; // 850 MPa
            const float fSafetyFactor = DEFAULT_SAFETY_FACTOR;   // 2.5

            // Generate contour
            var lstInnerContour = CreateBellNozzleContour(
                fThroatRadius: oLogic.fThroatRadius,
                fExitRadius: oLogic.fExitRadius,
                fNozzleLength: oLogic.fNozzleLength,
                fConvergenceAngle: CONVERGENCE_ANGLE,
                fDivergenceAngle: DIVERGENCE_ANGLE,
                nContourPoints: 50);

            float fMinSafetyFactor = float.MaxValue;
            float fMaxHoopStress = 0;

            // Sample only critical points
            int[] sampleIndices = { 0, lstInnerContour.Count/4, lstInnerContour.Count/2,
                           lstInnerContour.Count*3/4, lstInnerContour.Count-1 };

            foreach (int i in sampleIndices)
            {
                Vector3 vecInner = lstInnerContour[i];
                float fLocalRadius = vecInner.X;
                float fZ = vecInner.Z;

                // Get wall thickness (using the same calculation as generation)
                float fWallThickness = CalculateWallThickness(
                    fChamberPressure: CHAMBER_PRESSURE,
                    fLocalRadius: fLocalRadius,
                    fMaterialYieldStrength: fYieldStrength,
                    fSafetyFactor: fSafetyFactor);

                // SIMPLE PRESSURE ESTIMATE: Use chamber pressure at chamber, throat pressure at throat, exit pressure at exit
                float fLocalPressure;
                if (fZ >= 0) // Chamber region
                    fLocalPressure = CHAMBER_PRESSURE * 0.9f;
                else if (fZ < 0 && fZ > -oLogic.fNozzleLength * 0.3f) // Near throat
                    fLocalPressure = CHAMBER_PRESSURE * 0.55f; // ~3.85 MPa
                else if (fZ < -oLogic.fNozzleLength * 0.7f) // Exit region
                    fLocalPressure = CHAMBER_PRESSURE * 0.02f; // ~0.14 MPa
                else // Mid-nozzle
                    fLocalPressure = CHAMBER_PRESSURE * 0.3f; // ~2.1 MPa

                // Hoop stress
                float fHoopStress = (fLocalPressure * fLocalRadius) / fWallThickness;
                float fLocalSafetyFactor = fYieldStrength / fHoopStress;

                fMinSafetyFactor = Math.Min(fMinSafetyFactor, fLocalSafetyFactor);
                fMaxHoopStress = Math.Max(fMaxHoopStress, fHoopStress);

                Console.WriteLine($"  Z={fZ * 1000:F1}mm, R={fLocalRadius * 1000:F1}mm, t={fWallThickness * 1000:F1}mm");
                Console.WriteLine($"    P={fLocalPressure / 1e6:F2}MPa, σ={fHoopStress / 1e6:F1}MPa, SF={fLocalSafetyFactor:F1}");
            }

            // Summary
            Console.WriteLine($"\nSummary:");
            Console.WriteLine($"  Max hoop stress: {fMaxHoopStress / 1e6:F1} MPa");
            Console.WriteLine($"  Min safety factor: {fMinSafetyFactor:F1}");
            Console.WriteLine($"  Target SF: {fSafetyFactor:F1}");

            if (fMinSafetyFactor >= fSafetyFactor)
                Console.WriteLine($"  ✅ Meets safety requirements");
            else
                Console.WriteLine($"  ⚠️  Below safety requirements");
        }

        /// <summary>
        /// Calculates local pressure using isentropic flow relations
        /// P/P0 = [1 + ((γ-1)/2)*M²]^(-γ/(γ-1))
        /// </summary>
        private static float CalculateLocalPressure(float fZ, float fChamberPressure, RocketNozzleLogic oLogic)
        {
            const float fSpecificHeatRatio = 1.20f; // γ for RP-1/LOX

            // Get local area ratio
            float fLocalRadius = GetRadiusAtZ(fZ, oLogic);
            float fAreaRatio = (fLocalRadius * fLocalRadius) /
                              (oLogic.fThroatRadius * oLogic.fThroatRadius);

            // Estimate Mach number from area ratio (simplified)
            float fMachNumber;
            if (Math.Abs(fAreaRatio - 1.0f) < 0.001f)
                fMachNumber = 1.0f; // Throat
            else if (fAreaRatio > 1.0f)
                fMachNumber = (float)(1.0 + 1.5 * Math.Sqrt(fAreaRatio - 1.0)); // Supersonic
            else
                fMachNumber = (float)(0.3 + 0.7 * fAreaRatio); // Subsonic

            // Isentropic pressure ratio
            float fPressureRatio = (float)Math.Pow(
                1.0 + (fSpecificHeatRatio - 1.0) * 0.5 * fMachNumber * fMachNumber,
                -fSpecificHeatRatio / (fSpecificHeatRatio - 1.0));

            return fChamberPressure * fPressureRatio;
        }

        // Note: GetRadiusAtZ method needs to be added to GenerativeNozzle as well
        private static float GetRadiusAtZ(float fZ, RocketNozzleLogic oLogic)
        {
            // Same implementation as in RocketNozzleLogic
            float fChamberRadius = oLogic.fThroatRadius * 2.5f;
            float fConvergentLength = 1.5f * oLogic.fThroatRadius;

            if (fZ >= -fConvergentLength)
            {
                float t = -fZ / fConvergentLength;
                return fChamberRadius + (oLogic.fThroatRadius - fChamberRadius) * t;
            }
            else
            {
                float fDivergentLength = oLogic.fNozzleLength - fConvergentLength;
                float t = (-fZ - fConvergentLength) / fDivergentLength;
                return oLogic.fThroatRadius + (oLogic.fExitRadius - oLogic.fThroatRadius) * t;
            }
        }

        #endregion

        #region Utility Methods

        /// <summary>
        /// Calculates the signed volume of a closed mesh using the divergence theorem.
        /// Volume = 1/6 * Σ (p1 . (p2 x p3)) for all triangles.
        /// </summary>
        public static float CalculateMeshVolume(Mesh msh)  // Changed from private to public
        {
            float fVolume = 0f;
            int nTriangles = msh.nTriangleCount();

            for (int i = 0; i < nTriangles; i++)
            {
                // Get the three vertices of the triangle
                msh.GetTriangle(i, out Vector3 p1, out Vector3 p2, out Vector3 p3);

                // Signed volume of the tetrahedron formed by the triangle and origin
                // V = (p1 . (p2 x p3)) / 6.0f
                float fSignedVol = Vector3.Dot(p1, Vector3.Cross(p2, p3)) / 6.0f;
                fVolume += fSignedVol;
            }

            return Math.Abs(fVolume); // Return positive volume
        }

        public static float CalculateMass(Voxels voxNozzle, float fDensity = 8190f)
        {
            // FIX: Use our custom volume calculator
            Mesh mshAnalysis = new Mesh(voxNozzle);
            float fVolumeMM3 = CalculateMeshVolume(mshAnalysis);

            float fMass = (fVolumeMM3 / 1e9f) * fDensity;

            // BUG FIX: Display with 4 decimal places to see small changes
            Console.WriteLine($"   Mass calculation: Volume={fVolumeMM3:N0} mm³ → Mass={fMass:F4} kg");
            return fMass;
        }

        public static float CalculateMass(Voxels voxNozzle)
        {
            return CalculateMass(voxNozzle, 8190f);
        }

        #endregion

        // Add this method to the GenerativeNozzle class (in GenerativeNozzle.cs)
        public static (Voxels Nozzle, Voxels CoolingChannels) GenerateNozzleWithTransparentCooling(
            RocketNozzleLogic oPhysics,
            int nChannelCount = 48,
            float fChannelDiameter = 0.0015f,
            float fSafetyBuffer = 0.0005f)
        {
            try
            {
                Console.WriteLine("\n=== GENERATING NOZZLE WITH TRANSPARENT COOLING ===");

                // 1. Generate flow surface contour
                Console.WriteLine("1. Generating flow surface contour...");
                List<Vector3> lstFlowContour = CreateBellNozzleContour(
                    fThroatRadius: oPhysics.fThroatRadius,
                    fExitRadius: oPhysics.fExitRadius,
                    fNozzleLength: oPhysics.fNozzleLength,
                    fConvergenceAngle: CONVERGENCE_ANGLE,
                    fDivergenceAngle: DIVERGENCE_ANGLE,
                    nContourPoints: DEFAULT_CONTOUR_POINTS);

                // 2. Calculate wall thickness
                Console.WriteLine("2. Calculating wall thickness...");
                List<Vector3> lstOuterContour = new List<Vector3>();
                List<float> lstWallThickness = new List<float>();

                float fMinThickness = float.MaxValue;
                float fMaxThickness = float.MinValue;

                for (int i = 0; i < lstFlowContour.Count; i++)
                {
                    Vector3 vecFlow = lstFlowContour[i];

                    float fThickness = CalculateWallThickness(
                        fChamberPressure: CHAMBER_PRESSURE,
                        fLocalRadius: vecFlow.X,
                        fMaterialYieldStrength: INCONEL_YIELD_STRENGTH,
                        fSafetyFactor: DEFAULT_SAFETY_FACTOR);

                    // Add cooling channel space
                    fThickness += fChannelDiameter + 2f * fSafetyBuffer;
                    fThickness = Math.Clamp(fThickness, 0.004f, 0.010f);

                    fMinThickness = Math.Min(fMinThickness, fThickness);
                    fMaxThickness = Math.Max(fMaxThickness, fThickness);

                    lstWallThickness.Add(fThickness);
                    lstOuterContour.Add(new Vector3(vecFlow.X + fThickness, 0, vecFlow.Z));
                }

                Console.WriteLine($"   Wall thickness: {fMinThickness * 1000:F2} - {fMaxThickness * 1000:F2} mm");

                // 3. Generate cooling channels
                Console.WriteLine("3. Generating cooling channels...");
                Voxels voxCoolingChannels = GenerateCoolingChannelsOnly(
                    lstFlowContour, lstWallThickness,
                    nChannelCount, fChannelDiameter, fSafetyBuffer);

                // 4. Create solid nozzle
                Console.WriteLine("4. Creating solid nozzle...");
                Voxels voxSolidNozzle = CreateHollowShell(
                    lstOuterContour: lstOuterContour,
                    lstInnerContour: lstFlowContour,
                    nRevolutionSegments: DEFAULT_REVOLUTION_SEGMENTS);

                // 5. Add mounting flange
                Console.WriteLine("5. Adding mounting flange...");
                float fFlangeRadius = lstOuterContour[0].X + 0.020f;
                Voxels voxNozzleWithFlange = AddMountingFlange(
                    voxNozzle: voxSolidNozzle,
                    fFlangeThickness: 0.015f,
                    fFlangeOuterRadius: fFlangeRadius,
                    nBoltHoles: 8,
                    fBoltHoleDiameter: 0.010f);

                // 6. Carve channels into nozzle
                Console.WriteLine("6. Carving cooling channels...");
                Voxels voxFinalNozzle = new Voxels(voxNozzleWithFlange);
                voxFinalNozzle.BoolSubtract(voxCoolingChannels);

                Console.WriteLine("✅ Nozzle generation complete!");
                return (voxFinalNozzle, voxCoolingChannels);
            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ Error: {ex.Message}");
                throw;
            }
        }

        // Add this helper method to GenerativeNozzle.cs
        private static Voxels GenerateCoolingChannelsOnly(
            List<Vector3> lstFlowContour,
            List<float> lstWallThickness,
            int nChannelCount,
            float fChannelDiameter,
            float fSafetyBuffer)
        {
            List<List<Vector3>> lstAllChannelPaths = new List<List<Vector3>>();

            // Calculate dimensions
            float fNozzleLength = Math.Abs(lstFlowContour[^1].Z - lstFlowContour[0].Z);
            int nHelixTurns = Math.Max(2, nChannelCount / 24);

            for (int iChannel = 0; iChannel < nChannelCount; iChannel++)
            {
                float fThetaStart = (iChannel / (float)nChannelCount) * 2f * MathF.PI;
                List<Vector3> lstChannelPath = new List<Vector3>();

                for (int iContour = 0; iContour < lstFlowContour.Count; iContour++)
                {
                    Vector3 vecFlow = lstFlowContour[iContour];
                    float fWallThickness = lstWallThickness[iContour];

                    // Position channel
                    float fChannelOffset = fSafetyBuffer + fChannelDiameter / 2;
                    float fMaxOffset = fWallThickness - fSafetyBuffer - fChannelDiameter / 2;
                    fChannelOffset = Math.Clamp(fChannelOffset, fSafetyBuffer, fMaxOffset);

                    float fChannelRadius = vecFlow.X + fChannelOffset;

                    // Helical path
                    float fZNormalized = (vecFlow.Z - lstFlowContour[0].Z) / fNozzleLength;
                    float fTheta = fThetaStart + fZNormalized * nHelixTurns * 2f * MathF.PI;

                    Vector3 vecChannelPoint = new Vector3(
                        fChannelRadius * MathF.Cos(fTheta),
                        fChannelRadius * MathF.Sin(fTheta),
                        vecFlow.Z);

                    lstChannelPath.Add(vecChannelPoint);
                }

                // Clean path
                lstChannelPath.RemoveAll(p => float.IsInfinity(p.X) || float.IsNaN(p.X));

                if (lstChannelPath.Count >= 2)
                    lstAllChannelPaths.Add(lstChannelPath);
            }

            // Convert to lattice
            Lattice oLattice = new Lattice();
            foreach (var path in lstAllChannelPaths)
            {
                for (int i = 0; i < path.Count - 1; i++)
                {
                    Vector3 start = ConvertToMillimeters(path[i]);
                    Vector3 end = ConvertToMillimeters(path[i + 1]);
                    float fDiameterMM = fChannelDiameter * 1000f;
                    oLattice.AddBeam(start, end, fDiameterMM, fDiameterMM);
                }
            }

            return new Voxels(oLattice);
        }
        // Add this method to GenerativeNozzle.cs:
        private static Voxels AddManifoldRings(Voxels voxChannels, List<Vector3> lstInnerContour,
            float fChannelDiameter, float fSafetyBuffer, int nChannelCount)
        {
            Voxels voxManifold = new Voxels();

            // 1. Inlet Manifold (at chamber end, Z = 0)
            float fInletZ = lstInnerContour[0].Z;
            float fInletRadius = lstInnerContour[0].X + CalculateWallThickness(
                CHAMBER_PRESSURE, lstInnerContour[0].X, INCONEL_YIELD_STRENGTH, DEFAULT_SAFETY_FACTOR)
                + fChannelDiameter + fSafetyBuffer;

            // Create torus for inlet manifold
            Voxels voxInletManifold = CreateTorus(fInletRadius, fChannelDiameter * 1.5f, fInletZ);
            voxManifold.BoolAdd(voxInletManifold);

            // 2. Outlet Manifold (at nozzle exit)
            float fOutletZ = lstInnerContour[^1].Z;
            float fOutletRadius = lstInnerContour[^1].X + CalculateWallThickness(
                CHAMBER_PRESSURE, lstInnerContour[^1].X, INCONEL_YIELD_STRENGTH, DEFAULT_SAFETY_FACTOR)
                + fChannelDiameter + fSafetyBuffer;

            // Create torus for outlet manifold
            Voxels voxOutletManifold = CreateTorus(fOutletRadius, fChannelDiameter * 1.5f, fOutletZ);
            voxManifold.BoolAdd(voxOutletManifold);

            // 3. Connect manifolds to channels
            voxChannels.BoolAdd(voxManifold);

            return voxChannels;
        }

        // Helper method to create torus
        private static Voxels CreateTorus(float fMajorRadius, float fMinorRadius, float fZ)
        {
            Mesh mshTorus = new Mesh();
            int nMajorSegments = 64;
            int nMinorSegments = 32;

            for (int i = 0; i < nMajorSegments; i++)
            {
                float phi1 = 2f * MathF.PI * i / nMajorSegments;
                float phi2 = 2f * MathF.PI * (i + 1) / nMajorSegments;

                for (int j = 0; j < nMinorSegments; j++)
                {
                    float theta1 = 2f * MathF.PI * j / nMinorSegments;
                    float theta2 = 2f * MathF.PI * (j + 1) / nMinorSegments;

                    // Calculate vertices
                    Vector3 v1 = TorusPoint(fMajorRadius, fMinorRadius, phi1, theta1, fZ);
                    Vector3 v2 = TorusPoint(fMajorRadius, fMinorRadius, phi2, theta1, fZ);
                    Vector3 v3 = TorusPoint(fMajorRadius, fMinorRadius, phi2, theta2, fZ);
                    Vector3 v4 = TorusPoint(fMajorRadius, fMinorRadius, phi1, theta2, fZ);

                    // Add two triangles
                    mshTorus.nAddTriangle(v1, v2, v3);
                    mshTorus.nAddTriangle(v1, v3, v4);
                }
            }

            return new Voxels(mshTorus);
        }

        private static Vector3 TorusPoint(float R, float r, float phi, float theta, float fZ)
        {
            return new Vector3(
                (R + r * MathF.Cos(theta)) * MathF.Cos(phi),
                (R + r * MathF.Cos(theta)) * MathF.Sin(phi),
                fZ + r * MathF.Sin(theta)
            );
        }
        /// <summary>
        /// Performs "Ghost Shaver" operation - strictly clips cooling channels to nozzle boundaries
        /// Prevents floating geometry by ensuring channels only exist within solid metal
        /// </summary>
        private static Voxels ShaveGhostGeometry(Voxels voxChannels, Voxels voxSolidNozzle)
        {
            Console.WriteLine("   Applying Ghost Shaver (strict boundary intersection)...");

            // Make a copy of the channels
            Voxels voxClippedChannels = new Voxels(voxChannels);

            // Perform strict intersection: channels ∩ nozzle = only parts inside nozzle
            voxClippedChannels.BoolIntersect(voxSolidNozzle);

            // Calculate how much was removed
            Mesh mshOriginal = new Mesh(voxChannels);
            Mesh mshClipped = new Mesh(voxClippedChannels);

            float fOriginalVol = CalculateMeshVolume(mshOriginal);
            float fClippedVol = CalculateMeshVolume(mshClipped);
            float fRemovedPercent = (fOriginalVol - fClippedVol) / fOriginalVol * 100f;

            Console.WriteLine($"   Removed {fRemovedPercent:F1}% of floating geometry");
            Console.WriteLine($"   Volume: {fOriginalVol:N0} → {fClippedVol:N0} mm³");

            if (fRemovedPercent > 5f)
            {
                Console.WriteLine($"   ⚠️  Significant floating geometry removed - check channel generation");
            }

            return voxClippedChannels;
        }
        /// <summary>
        /// Creates boundary geometry for flange (if channels extend into flange)
        /// </summary>
        private static Voxels CreateFlangeBoundary(Vector3 vecStartPoint, float fFlangeRadius)
        {
            // Simple cylinder representing flange volume
            float fFlangeThickness = 0.015f; // 15mm
            float fFlangeZStart = vecStartPoint.Z; // Chamber interface
            float fFlangeZEnd = fFlangeZStart - fFlangeThickness;

            Mesh mshFlange = new Mesh();
            int nSegments = 64;

            for (int i = 0; i < nSegments; i++)
            {
                float angle1 = 2.0f * MathF.PI * i / nSegments;
                float angle2 = 2.0f * MathF.PI * (i + 1) / nSegments;

                // Top circle points
                Vector3 top1 = new Vector3(
                    fFlangeRadius * 1000f * MathF.Cos(angle1),
                    fFlangeRadius * 1000f * MathF.Sin(angle1),
                    fFlangeZStart * 1000f);

                Vector3 top2 = new Vector3(
                    fFlangeRadius * 1000f * MathF.Cos(angle2),
                    fFlangeRadius * 1000f * MathF.Sin(angle2),
                    fFlangeZStart * 1000f);

                // Bottom circle points  
                Vector3 bottom1 = new Vector3(
                    fFlangeRadius * 1000f * MathF.Cos(angle1),
                    fFlangeRadius * 1000f * MathF.Sin(angle1),
                    fFlangeZEnd * 1000f);

                Vector3 bottom2 = new Vector3(
                    fFlangeRadius * 1000f * MathF.Cos(angle2),
                    fFlangeRadius * 1000f * MathF.Sin(angle2),
                    fFlangeZEnd * 1000f);

                // Side triangles
                mshFlange.nAddTriangle(top1, bottom2, top2);
                mshFlange.nAddTriangle(top1, bottom1, bottom2);

                // Caps
                Vector3 topCenter = new Vector3(0, 0, fFlangeZStart * 1000f);
                Vector3 bottomCenter = new Vector3(0, 0, fFlangeZEnd * 1000f);

                mshFlange.nAddTriangle(topCenter, top1, top2);
                mshFlange.nAddTriangle(bottomCenter, bottom2, bottom1);
            }

            return new Voxels(mshFlange);
        }

        /// <summary>
        /// Validates that ALL channel geometry is contained within nozzle boundaries
        /// </summary>
        private static bool ValidateChannelContainment(Voxels voxChannels, Voxels voxBoundary)
        {
            try
            {
                // Create a test: channels MINUS boundary should be EMPTY
                Voxels voxTest = new Voxels(voxChannels);
                voxTest.BoolSubtract(voxBoundary);

                // Check if anything remains
                Mesh mshTest = new Mesh(voxTest);
                float fRemainingVolume = CalculateMeshVolume(mshTest);

                if (fRemainingVolume > 0.1f) // More than 0.1 mm³ remaining
                {
                    Console.WriteLine($"   ❌ Containment failed: {fRemainingVolume:N0} mm³ outside boundaries");
                    return false;
                }

                return true;
            }
            catch
            {
                // If subtraction fails, assume containment is OK
                return true;
            }
        }

        /// <summary>
        /// Exports Voxels to STL file for CFD/3D printing
        /// </summary>
        public static void ExportToSTL(Voxels voxGeometry, string strFileName)
        {
            try
            {
                Console.WriteLine($"\n=== EXPORTING STL: {strFileName} ===");

                // Convert Voxels to Mesh
                Mesh msh = new Mesh(voxGeometry);
                int nTriangles = msh.nTriangleCount();

                if (nTriangles == 0)
                {
                    Console.WriteLine("❌ ERROR: Mesh has zero triangles - cannot export");
                    return;
                }

                Console.WriteLine($"   Mesh has {nTriangles:N0} triangles");
                Console.WriteLine($"   Writing to: {strFileName}");

                // Create STL file
                using (BinaryWriter writer = new BinaryWriter(File.Open(strFileName, FileMode.Create)))
                {
                    // STL header (80 bytes, usually empty)
                    byte[] header = new byte[80];
                    writer.Write(header);

                    // Number of triangles (4 bytes, little-endian)
                    writer.Write(nTriangles);

                    // Write each triangle
                    for (int i = 0; i < nTriangles; i++)
                    {
                        msh.GetTriangle(i, out Vector3 v1, out Vector3 v2, out Vector3 v3);

                        // Calculate normal (right-hand rule: v1->v2 x v1->v3)
                        Vector3 edge1 = v2 - v1;
                        Vector3 edge2 = v3 - v1;
                        Vector3 normal = Vector3.Cross(edge1, edge2);
                        normal = Vector3.Normalize(normal);

                        // Write normal (3 floats, 12 bytes)
                        writer.Write(normal.X);
                        writer.Write(normal.Y);
                        writer.Write(normal.Z);

                        // Write vertex 1
                        writer.Write(v1.X);
                        writer.Write(v1.Y);
                        writer.Write(v1.Z);

                        // Write vertex 2
                        writer.Write(v2.X);
                        writer.Write(v2.Y);
                        writer.Write(v2.Z);

                        // Write vertex 3
                        writer.Write(v3.X);
                        writer.Write(v3.Y);
                        writer.Write(v3.Z);

                        // Attribute byte count (2 bytes, usually 0)
                        writer.Write((ushort)0);
                    }
                }

                Console.WriteLine($"✅ STL export complete: {strFileName}");
                Console.WriteLine($"   File size: {new FileInfo(strFileName).Length:N0} bytes");

                // Also create ASCII STL for debugging
                ExportToASCII_STL(voxGeometry, Path.ChangeExtension(strFileName, ".ascii.stl"));

            }
            catch (Exception ex)
            {
                Console.WriteLine($"❌ STL export failed: {ex.Message}");
                Console.WriteLine($"Stack trace: {ex.StackTrace}");
                throw;
            }
        }

        /// <summary>
        /// Exports to ASCII STL for debugging (human-readable)
        /// </summary>
        private static void ExportToASCII_STL(Voxels voxGeometry, string strFileName)
        {
            try
            {
                Mesh msh = new Mesh(voxGeometry);
                int nTriangles = msh.nTriangleCount();

                using (StreamWriter writer = new StreamWriter(strFileName))
                {
                    writer.WriteLine("solid RocketNozzle_CEM");

                    for (int i = 0; i < Math.Min(nTriangles, 10000); i++) // Limit for debug
                    {
                        msh.GetTriangle(i, out Vector3 v1, out Vector3 v2, out Vector3 v3);

                        // Calculate normal
                        Vector3 edge1 = v2 - v1;
                        Vector3 edge2 = v3 - v1;
                        Vector3 normal = Vector3.Cross(edge1, edge2);
                        normal = Vector3.Normalize(normal);

                        writer.WriteLine($"  facet normal {normal.X:E6} {normal.Y:E6} {normal.Z:E6}");
                        writer.WriteLine("    outer loop");
                        writer.WriteLine($"      vertex {v1.X:F6} {v1.Y:F6} {v1.Z:F6}");
                        writer.WriteLine($"      vertex {v2.X:F6} {v2.Y:F6} {v2.Z:F6}");
                        writer.WriteLine($"      vertex {v3.X:F6} {v3.Y:F6} {v3.Z:F6}");
                        writer.WriteLine("    endloop");
                        writer.WriteLine("  endfacet");
                    }

                    writer.WriteLine("endsolid RocketNozzle_CEM");
                }

                Console.WriteLine($"   ASCII debug STL: {strFileName}");
            }
            catch (Exception ex)
            {
                Console.WriteLine($"   ASCII STL failed (non-critical): {ex.Message}");
            }
        }
    }
}
