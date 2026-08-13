using System;

namespace Red_CEM
{
    public class RocketNozzleLogic
    {
        // Constants from blueprint
        private const float UNIVERSAL_GAS_CONSTANT = 8314.46f;     // J/(kmol·K)
        private const float STANDARD_GRAVITY = 9.80665f;           // m/s²
        private const float SEA_LEVEL_PRESSURE = 101325f;          // Pa

        // Geometric Parameters (will be set by GenerateNozzle)
        public float fThroatRadius { get; private set; }           // meters
        public float fExitRadius { get; private set; }             // meters
        public float fNozzleLength { get; private set; }           // meters

        // Thermodynamic Properties (input parameters)
        public float fGamma { get; private set; }                  // Specific heat ratio
        public float fMolecularWeight { get; private set; }        // kg/mol
        public float fChamberTemperature { get; private set; }     // Kelvin

        public float fChamberPressure;                              // Chamber pressure in Pascals

        // Performance Metrics (will be set by GenerateNozzle)
        public float fMassFlowRate { get; private set; }           // kg/s
        public float fSpecificImpulse { get; private set; }        // seconds
        public float fExpansionRatio { get; private set; }         // Area ratio (Ae/At)

        // Constructor to set thermodynamic properties
        public RocketNozzleLogic(float gamma = 1.2f, float molecularWeight = 0.022f,
                                float chamberTemperature = 3000.0f)
        {
            fGamma = gamma;
            fMolecularWeight = molecularWeight;                    // kg/mol (22 g/mol = 0.022 kg/mol)
            fChamberTemperature = chamberTemperature;
        }

        /// <summary>
        /// Main nozzle design method following Sutton's Rocket Propulsion Elements
        /// </summary>
        public void GenerateNozzle(float fThrust, float fChamberPressure,
                                  float fAmbientPressure = 101325f)
        {
            // Validate inputs
            ValidateInputs(fThrust, fChamberPressure, fAmbientPressure);

            this.fChamberPressure = fChamberPressure;

            // Step 1: Calculate specific gas constant (R) in J/(kg·K)
            // R = R_universal / MolecularWeight
            float R = UNIVERSAL_GAS_CONSTANT / (fMolecularWeight * 1000f); // Convert MW to kg/kmol

            // Step 2: Calculate exhaust velocity (Ve) for ideal expansion (Pe = Pa)
            // Equation 3-16 from Sutton: Ve = √[(2γ/(γ-1)) * R * Tc * (1 - (Pe/Pc)^((γ-1)/γ))]
            // For ideal expansion, Pe = Pa
            float pressureRatio = fAmbientPressure / fChamberPressure;
            float exponent = (fGamma - 1f) / fGamma;
            float term1 = (2f * fGamma) / (fGamma - 1f);
            float term2 = R * fChamberTemperature;
            float term3 = 1f - MathF.Pow(pressureRatio, exponent);

            float Ve = MathF.Sqrt(term1 * term2 * term3);

            // Step 3: Calculate mass flow rate (ṁ)
            // Thrust equation: F = ṁ * Ve + (Pe - Pa) * Ae
            // For ideal expansion (Pe = Pa): F = ṁ * Ve
            fMassFlowRate = fThrust / Ve;

            // Step 4: Calculate throat area (At) and radius (Rt)
            // Equation 3-24 from Sutton: ṁ = (Pc * At) / √(Tc) * √(γ/R) * [(γ+1)/2]^[-(γ+1)/(2(γ-1))]
            // Rearranged for At: At = ṁ * √(Tc) / (Pc * √(γ/R) * [(γ+1)/2]^[-(γ+1)/(2(γ-1))])
            float sqrtTc = MathF.Sqrt(fChamberTemperature);
            float sqrtGammaOverR = MathF.Sqrt(fGamma / R);
            float gammaFactor1 = (fGamma + 1f) / 2f;
            float gammaExponent = -(fGamma + 1f) / (2f * (fGamma - 1f));
            float gammaFactor2 = MathF.Pow(gammaFactor1, gammaExponent);

            float At = fMassFlowRate * sqrtTc / (fChamberPressure * sqrtGammaOverR * gammaFactor2);
            fThroatRadius = MathF.Sqrt(At / MathF.PI);

            // Step 5: Calculate expansion ratio (ε) and exit radius (Re)
            // For ideal expansion: Pe = Pa
            // Equation 3-30 from Sutton: Ae/At = [1/Me] * [(1 + (γ-1)/2 * Me²) / ((γ+1)/2)]^[(γ+1)/(2(γ-1))]
            // Where Me comes from: Pe/Pc = [1 + (γ-1)/2 * Me²]^[-(γ/(γ-1))]

            // Solve for Me from pressure ratio
            float peOverPc = fAmbientPressure / fChamberPressure;
            float meSquared = 2f / (fGamma - 1f) * (MathF.Pow(peOverPc, -((fGamma - 1f) / fGamma)) - 1f);
            float Me = MathF.Sqrt(meSquared);

            // Calculate area ratio (ε)
            float termA = 1f / Me;
            float termB = (1f + (fGamma - 1f) / 2f * meSquared) / ((fGamma + 1f) / 2f);
            float termC = (fGamma + 1f) / (2f * (fGamma - 1f));

            fExpansionRatio = termA * MathF.Pow(termB, termC);

            // Calculate exit area and radius
            float Ae = fExpansionRatio * At;
            fExitRadius = MathF.Sqrt(Ae / MathF.PI);

            // Step 6: Calculate specific impulse (Isp)
            // Isp = Ve / g₀
            fSpecificImpulse = Ve / STANDARD_GRAVITY;

            // Step 7: Estimate nozzle length (15° half-angle conical approximation)
            // For a 15° half-angle conical nozzle: L = (Re - Rt) / tan(15°)
            float halfAngleRad = 15f * MathF.PI / 180f;
            fNozzleLength = (fExitRadius - fThroatRadius) / MathF.Tan(halfAngleRad);

            // Validate results
            ValidateResults();
        }

        /// <summary>
        /// Calculates gas-side heat transfer coefficient using Bartz equation
        /// Reference: "Turbulent Boundary-Layer Heat Transfer from Rapidly Accelerating Flow of Rocket Combustion Gases and of Heated Air"
        /// D. Bartz, NASA JPL, 1957
        /// </summary>
        public static float CalculateHeatTransferCoefficient(float fZ, RocketNozzleLogic oLogic)
        {
            // Input validation
            if (oLogic == null) throw new ArgumentNullException(nameof(oLogic));

            // Constants for RP-1/LOX combustion (typical values)
            const float fGasViscosity = 6.0e-5f;      // μ, Pa·s at ~3500K
            const float fGasSpecificHeat = 2200.0f;   // Cp, J/(kg·K)
            const float fPrandtlNumber = 0.70f;       // Pr, dimensionless
            const float fSpecificHeatRatio = 1.20f;   // γ, for RP-1/LOX
            const float fCharacteristicVelocity = 1800.0f; // C*, m/s (typical for RP-1/LOX)

            // Get throat parameters
            float fThroatRadius = oLogic.fThroatRadius;
            float fThroatDiameter = 2.0f * fThroatRadius; // D_*
            float fThroatArea = (float)(Math.PI * fThroatRadius * fThroatRadius); // A*

            // Get chamber pressure (convert to Pa if needed)
            float fChamberPressure = oLogic.fChamberPressure;

            // Throat curvature radius (from our design)
            float fThroatCurvatureRadius = fThroatRadius * 0.5f; // R_curve = 0.5 * R_throat

            // Calculate local radius at given Z
            // Note: This assumes linear interpolation for now - in practice, use actual contour
            float fLocalRadius = GetRadiusAtZ(fZ, oLogic);
            float fLocalArea = (float)(Math.PI * fLocalRadius * fLocalRadius);

            // Calculate area ratio
            float fAreaRatio = fThroatArea / fLocalArea;

            // Bartz equation components
            float fTerm1 = 0.026f / (float)Math.Pow(fThroatDiameter, 0.2); // 0.026 / D_*^0.2
            float fTerm2 = (float)Math.Pow(fGasViscosity, 0.2) * fGasSpecificHeat /
                           (float)Math.Pow(fPrandtlNumber, 0.6); // μ^0.2 * Cp / Pr^0.6
            float fTerm3 = (float)Math.Pow(fChamberPressure / fCharacteristicVelocity, 0.8); // (Pc/C*)^0.8
            float fTerm4 = (float)Math.Pow(fThroatDiameter / fThroatCurvatureRadius, 0.1); // (D_*/Rc)^0.1

            // Sigma correction factor (simplified - full version depends on wall temp ratio)
            float fSigma = CalculateSigmaCorrection(fZ, oLogic);

            // Complete Bartz equation
            float fHeatTransferCoefficient = fTerm1 * fTerm2 * fTerm3 * fTerm4 *
                                             (float)Math.Pow(fAreaRatio, 0.9) * fSigma;

            return fHeatTransferCoefficient; // W/(m²·K)
        }

        /// <summary>
        /// Calculates sigma correction factor for Bartz equation
        /// σ = [(T_wg/T_0) * (1 + ((γ-1)/2)*M²)]^-0.68 * [1 + ((γ-1)/2)*M²]^-0.12
        /// Simplified for preliminary design
        /// </summary>
        private static float CalculateSigmaCorrection(float fZ, RocketNozzleLogic oLogic)
        {
            const float fSpecificHeatRatio = 1.20f;
            const float fWallToStagnationTempRatio = 0.3f; // T_wg/T_0 (approx for cooled walls)

            // Calculate local Mach number (simplified using area ratio)
            float fLocalRadius = GetRadiusAtZ(fZ, oLogic);
            float fAreaRatio = (fLocalRadius * fLocalRadius) /
                              (oLogic.fThroatRadius * oLogic.fThroatRadius);

            // Isentropic flow relation for Mach number from area ratio
            // For γ=1.2: A/A* = (1/M) * [(2/(γ+1)) * (1 + ((γ-1)/2)*M²)]^((γ+1)/(2*(γ-1)))
            // Solve iteratively (simplified approximation for subsonic/supersonic)
            float fMachNumber;
            if (fAreaRatio < 1.001f) // At throat
                fMachNumber = 1.0f;
            else if (fZ < -oLogic.fNozzleLength * 0.5f) // Divergent section (supersonic)
                fMachNumber = (float)(1.0 + 2.5 * Math.Sqrt(fAreaRatio - 1.0));
            else // Convergent section (subsonic)
                fMachNumber = (float)(1.0 - 0.8 * Math.Sqrt(1.0 - fAreaRatio));

            fMachNumber = Math.Max(0.1f, Math.Min(5.0f, fMachNumber)); // Clamp

            float fMachTerm = 1.0f + (fSpecificHeatRatio - 1.0f) * 0.5f * fMachNumber * fMachNumber;

            // Sigma calculation
            float fSigma = (float)(Math.Pow(fWallToStagnationTempRatio * fMachTerm, -0.68) *
                                  Math.Pow(fMachTerm, -0.12));

            return Math.Clamp(fSigma, 0.5f, 2.0f);
        }

        /// <summary>
        /// Gets radius at given Z coordinate (0 at chamber, negative downstream)
        /// Uses linear interpolation between known points
        /// </summary>
        private static float GetRadiusAtZ(float fZ, RocketNozzleLogic oLogic)
        {
            // For now, use simplified linear profile
            // Chamber radius (from our design convention)
            float fChamberRadius = oLogic.fThroatRadius * 2.5f;

            // Convergent length (from GenerativeNozzle constants)
            float fConvergentLength = 1.5f * oLogic.fThroatRadius;

            if (fZ >= -fConvergentLength) // Convergent section
            {
                float t = -fZ / fConvergentLength; // 0 at chamber, 1 at throat
                return fChamberRadius + (oLogic.fThroatRadius - fChamberRadius) * t;
            }
            else // Divergent section
            {
                float fDivergentLength = oLogic.fNozzleLength - fConvergentLength;
                float t = (-fZ - fConvergentLength) / fDivergentLength; // 0 at throat, 1 at exit
                return oLogic.fThroatRadius + (oLogic.fExitRadius - oLogic.fThroatRadius) * t;
            }
        }

        /// <summary>
        /// Validates input parameters for physical feasibility
        /// </summary>
        private void ValidateInputs(float thrust, float chamberPressure, float ambientPressure)
        {
            if (thrust <= 0)
                throw new ArgumentException("Thrust must be positive");
            if (chamberPressure <= 0)
                throw new ArgumentException("Chamber pressure must be positive");
            if (ambientPressure <= 0)
                throw new ArgumentException("Ambient pressure must be positive");
            if (chamberPressure <= ambientPressure)
                throw new ArgumentException("Chamber pressure must be greater than ambient pressure");
            if (fGamma <= 1.0f)
                throw new ArgumentException("Gamma must be greater than 1");
            if (fMolecularWeight <= 0)
                throw new ArgumentException("Molecular weight must be positive");
            if (fChamberTemperature <= 0)
                throw new ArgumentException("Chamber temperature must be positive");
        }

        /// <summary>
        /// Validates calculation results for physical feasibility
        /// </summary>
        private void ValidateResults()
        {
            if (fThroatRadius <= 0)
                throw new InvalidOperationException("Invalid throat radius calculation");
            if (fExitRadius <= fThroatRadius)
                throw new InvalidOperationException("Exit radius must be greater than throat radius");
            if (fExpansionRatio < 1)
                throw new InvalidOperationException("Expansion ratio must be greater than 1");
            if (fMassFlowRate <= 0)
                throw new InvalidOperationException("Invalid mass flow rate calculation");
            if (fSpecificImpulse <= 0)
                throw new InvalidOperationException("Invalid specific impulse calculation");
        }

        /// <summary>
        /// Helper method to run the 10kN engine calculation
        /// </summary>
        public static RocketNozzleLogic Calculate10kNEngine()
        {
            var nozzle = new RocketNozzleLogic(
                gamma: 1.2f,
                molecularWeight: 0.022f,      // 22 g/mol = 0.022 kg/mol
                chamberTemperature: 3000.0f
            );

            nozzle.GenerateNozzle(
                fThrust: 10000f,              // 10 kN
                fChamberPressure: 7.0e6f,     // 7 MPa = 7,000,000 Pa
                fAmbientPressure: 101325f     // Sea level pressure
            );

            return nozzle;
        }

        /// <summary>
        /// Prints the nozzle design results
        /// </summary>
        public void PrintResults()
        {
            Console.WriteLine("=== ROCKET NOZZLE DESIGN RESULTS (10kN Engine) ===");
            Console.WriteLine($"Thrust:              {10000:N0} N");
            Console.WriteLine($"Chamber Pressure:    {7e6 / 1e6:N2} MPa");
            Console.WriteLine($"Ambient Pressure:    {101325 / 1e3:N2} kPa");
            Console.WriteLine($"Gamma (γ):           {fGamma:N2}");
            Console.WriteLine($"Molecular Weight:    {fMolecularWeight * 1000:N1} g/mol");
            Console.WriteLine($"Chamber Temp:        {fChamberTemperature:N0} K");
            Console.WriteLine();
            Console.WriteLine("--- PERFORMANCE PARAMETERS ---");
            Console.WriteLine($"Mass Flow Rate:      {fMassFlowRate:N3} kg/s");
            Console.WriteLine($"Exhaust Velocity:    {fSpecificImpulse * STANDARD_GRAVITY:N0} m/s");
            Console.WriteLine($"Specific Impulse:    {fSpecificImpulse:N0} s");
            Console.WriteLine();
            Console.WriteLine("--- GEOMETRIC PARAMETERS ---");
            Console.WriteLine($"Throat Radius:       {fThroatRadius * 1000:N2} mm");
            Console.WriteLine($"Exit Radius:         {fExitRadius * 1000:N2} mm");
            Console.WriteLine($"Expansion Ratio:     {fExpansionRatio:N2}");
            Console.WriteLine($"Nozzle Length:       {fNozzleLength * 1000:N2} mm");
            Console.WriteLine($"Area Ratio (ε):      {fExpansionRatio:N2}");
            Console.WriteLine();
            Console.WriteLine("--- VALIDATION CHECKS ---");
            Console.WriteLine($"Throat Area:         {MathF.PI * fThroatRadius * fThroatRadius * 1e6:N2} mm²");
            Console.WriteLine($"Exit Area:           {MathF.PI * fExitRadius * fExitRadius * 1e6:N2} mm²");
            Console.WriteLine($"Pressure Ratio:      {101325f / 7e6f:N4}");
        }
    }
}
