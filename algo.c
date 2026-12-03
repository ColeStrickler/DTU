#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#define N_LOOPS     4
#define N_POSITIONS 16

/* Ordered from outermost to innermost loop. */
static const uint32_t bounds[N_LOOPS] = {
    100, 100, 100, 3
};
#define DEFAULT 0
uint64_t strides[N_LOOPS] = {
    DEFAULT,DEFAULT,DEFAULT,DEFAULT
};

/* Written by the compiler into configuration storage. */
static uint32_t increments[N_POSITIONS][N_LOOPS];



static void precompute_strides(void)
{
    int stride = 1;
    for (int loop = N_LOOPS-1; loop >= 0; loop--)
    {
        strides[loop] = stride;
        stride *= bounds[loop];
    }
}


/* ---------- Compiler work: once per configuration ---------- */

static void precompute_increments(void)
{
    for (unsigned position = 0; position < N_POSITIONS; ++position) {
        for (unsigned loop = 0; loop < N_LOOPS; ++loop) {
            increments[position][loop] =
                (position / strides[loop]) % bounds[loop];
        }
    }
}

/* ---------- Runtime work ---------- */

/*
 * Represents the existing unroll unit.
 * Runs ONCE for the request, producing the indices for slot zero.
 *
 * start_position is a flattened logical position, not a byte address.
 */
static void unroll_slot_zero(
    uint64_t start_position,
    uint32_t base_indices[N_LOOPS])
{
    assert(start_position < strides[0] * bounds[0]);

    for (unsigned loop = 0; loop < N_LOOPS; ++loop) {
        base_indices[loop] =
            (start_position / strides[loop]) % bounds[loop];
    }
}

/*
 * Software equivalent of a priority encoder.
 * The hardware would select the lowest set bit directly.
 */
static unsigned next_valid_position(uint32_t mask)
{
    assert(mask != 0);

    unsigned position = 0;
    while ((mask & 1u) == 0) {
        mask >>= 1;
        ++position;
    }

    return position;
}

/*
 * Compute one selected position directly from the saved base.
 * No division here, and no traversal of intermediate positions.
 *
 * Returns false if advancement goes beyond the entire loop nest.
 */
static bool indices_for_position(
    const uint32_t base_indices[N_LOOPS],
    unsigned position,
    uint32_t result[N_LOOPS])
{
    assert(position < N_POSITIONS);

    uint32_t carry = 0;

    for (int loop = N_LOOPS - 1; loop >= 0; --loop) {
        uint64_t sum =
            (uint64_t)base_indices[loop]
            + increments[position][loop]
            + carry;

        /*
         * Both operands are smaller than the bound.
         * Consequently, at most ONE subtraction is required.
         */
        carry = (sum >= bounds[loop]);

        if (carry)
            sum -= bounds[loop];

        result[loop] = (uint32_t)sum;
    }

    return carry == 0;
}

int main(void)
{
    precompute_strides();
    precompute_increments(); /* Compiler/configuration stage. */

    for (unsigned position = 0; position < N_POSITIONS; ++position) {
        printf("increments[%u] = [", position);
        for (unsigned loop = 0; loop < N_LOOPS; ++loop)
            printf("%s%u", loop == 0 ? "" : ", ",
                   (unsigned)increments[position][loop]);
        printf("]\n");
    }
    printf("\n");

    /*
     * Example request:
     *
     * Slot zero is logical position 29999:
     *     [0, 99, 99, 2]
     *
     * Only descriptor positions 2 and 10 are required.
     */
    uint32_t base_indices[N_LOOPS];
    unroll_slot_zero(29999, base_indices);

    uint32_t remaining_mask = (1u << 2) | (1u << 10);

    while (remaining_mask != 0) {
        unsigned position = next_valid_position(remaining_mask);
        uint32_t indices[N_LOOPS];

        if (!indices_for_position(base_indices, position, indices)) {
            fprintf(stderr, "Position exceeds the loop nest\n");
            return 1;
        }

        /*
         * Feed these indices into the existing AGU datapath.
         * Carry 'position' alongside the address as its placement tag.
         */
        printf("placement %u: indices [%u, %u, %u, %u]\n",
               position,
               indices[0], indices[1], indices[2], indices[3]);

        /* Remove the selected bit after accepting this calculation. */
        remaining_mask &= remaining_mask - 1;
    }

    return 0;
}
