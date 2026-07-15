#include <stdio.h>
#include <math.h>
#include "../src/slope.h"

// Test: Rolling least squares with inverse exponential input
// Input: y = 1 / e^(t/tau), which should have negative slope
void test_inverse_exponential()
{
    printf("\n=== Test: Inverse Exponential Input ===\n");
    
    RollingLS rls;
    rls_init(&rls);
    
    // Parameters for inverse exponential decay: y = exp(-t/tau)
    double tau = 5.0;  // time constant
    int num_samples = 50;
    
    printf("Generating %d samples of: y = exp(-t/%.1f)\n", num_samples, tau);
    printf("Expected: negative slope (decay)\n\n");
    printf("Sample | Time |   Value   | Slope   | Mean    | Variance\n");
    printf("-------|------|-----------|---------|---------|----------\n");
    
    for (int t = 0; t < num_samples; t++) {
        // Generate inverse exponential: y = exp(-t/tau)
        //double y = exp(-t / tau);
        double y = 0.0;
        rls_push(&rls, y);
        
        // Get statistics after we have enough samples
        if (rls.count >= N) {
            double slope = 0.0;
            double var = 0.0;
            float mean = 0.0;
            
            bool have_slope = rls_slope(&rls, &slope);
            bool have_var = rls_variance(&rls, &var);
            mean = rls_mean(&rls);
            
            if (t % 5 == 0 || t < 15) {  // Print every 5 samples after first 15
                printf("%6d | %4d | %9.6f | %7.5f | %7.5f | %8.6f\n",
                       t, t, y, slope, mean, var);
            }
        }
    }
    
    // Final statistics
    printf("\n--- Final Statistics ---\n");
    double final_slope = 0.0;
    double final_var = 0.0;
    float final_mean = rls_mean(&rls);
    bool have_final_slope = rls_slope(&rls, &final_slope);
    bool have_final_var = rls_variance(&rls, &final_var);
    
    printf("Count: %d\n", rls.count);
    printf("Mean: %.6f\n", final_mean);
    printf("Variance: %.6f\n", final_var);
    printf("Slope: %.6f (should be negative)\n", final_slope);
    
    // Verify results make sense
    if (have_final_slope && final_slope < 0) {
        printf("✓ PASS: Slope is negative as expected for decay\n");
    } else {
        printf("✗ FAIL: Slope should be negative for exponential decay\n");
    }
    
    if (final_var > 0) {
        printf("✓ PASS: Variance is positive\n");
    } else {
        printf("✗ FAIL: Variance should be positive\n");
    }
}

// Test: Rising inverse exponential (asymptotic rise to 1)
// Input: y = 1 - exp(-t/tau), which should have positive slope (decreasing)
void test_rising_exponential()
{
    printf("\n\n=== Test: Rising Exponential Input ===\n");
    
    RollingLS rls;
    rls_init(&rls);
    
    double tau = 3.0;  // time constant
    int num_samples = 50;
    
    printf("Generating %d samples of: y = 1 - exp(-t/%.1f)\n", num_samples, tau);
    printf("Expected: positive slope initially (rising), becoming negative (leveling off)\n\n");
    printf("Sample | Time |   Value   | Slope   | Mean    | Variance\n");
    printf("-------|------|-----------|---------|---------|----------\n");
    
    for (int t = 0; t < num_samples; t++) {
        // Generate rising exponential: y = 1 - exp(-t/tau)
        double y = 1.0 - exp(-t / tau);
        rls_push(&rls, y);
        
        if (rls.count >= N) {
            double slope = 0.0;
            double var = 0.0;
            float mean = 0.0;
            
            bool have_slope = rls_slope(&rls, &slope);
            bool have_var = rls_variance(&rls, &var);
            mean = rls_mean(&rls);
            
            if (t % 5 == 0 || t < 15) {
                printf("%6d | %4d | %9.6f | %7.5f | %7.5f | %8.6f\n",
                       t, t, y, slope, mean, var);
            }
        }
    }
    
    printf("\n--- Final Statistics ---\n");
    double final_slope = 0.0;
    double final_var = 0.0;
    float final_mean = rls_mean(&rls);
    bool have_final_slope = rls_slope(&rls, &final_slope);
    bool have_final_var = rls_variance(&rls, &final_var);
    
    printf("Count: %d\n", rls.count);
    printf("Mean: %.6f\n", final_mean);
    printf("Variance: %.6f\n", final_var);
    printf("Slope: %.6f (should be small/positive as curve levels off)\n", final_slope);
    
    if (have_final_var && final_var >= 0) {
        printf("✓ PASS: Variance is non-negative\n");
    } else {
        printf("✗ FAIL: Variance should be non-negative\n");
    }
}

int main()
{
    printf("====================================\n");
    printf("   Slope (RLS) Test Suite\n");
    printf("====================================\n");
    
    test_inverse_exponential();
    test_rising_exponential();
    
    printf("\n====================================\n");
    printf("   Tests Complete\n");
    printf("====================================\n");
    
    return 0;
}
