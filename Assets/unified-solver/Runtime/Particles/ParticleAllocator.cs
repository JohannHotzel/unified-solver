using System;

namespace UnifiedSolver
{
    /// <summary>
    /// Hands out particle slots of a fixed-capacity pool. Slots are stable for the lifetime of a particle, so
    /// constraints can refer to them. The solver simulates exactly the allocated slots.
    /// </summary>
    public sealed class ParticleAllocator
    {
        readonly bool[] allocated;
        readonly int[] freeSlots;
        int freeCount;
        int version;

        public ParticleAllocator(int capacity)
        {
            if (capacity < 1)
                throw new ArgumentOutOfRangeException(nameof(capacity), capacity, "capacity must be positive");

            allocated = new bool[capacity];
            freeSlots = new int[capacity];

            // Stack of free slots with the lowest slot on top, so fresh pools allocate 0, 1, 2, ...
            for (int i = 0; i < capacity; i++)
                freeSlots[i] = capacity - 1 - i;
            freeCount = capacity;
        }

        public int Capacity => allocated.Length;

        public int Count => Capacity - freeCount;

        /// <summary>Changes whenever the set of allocated slots changes.</summary>
        public int Version => version;

        public bool IsAllocated(int slot) => (uint)slot < (uint)allocated.Length && allocated[slot];

        /// <summary>Allocates <c>slots.Length</c> slots, or none if not enough are free.</summary>
        public bool TryAllocate(Span<int> slots)
        {
            if (slots.Length > freeCount)
                return false;

            for (int i = 0; i < slots.Length; i++)
            {
                int slot = freeSlots[--freeCount];
                allocated[slot] = true;
                slots[i] = slot;
            }

            if (slots.Length > 0)
                version++;
            return true;
        }

        public void Free(ReadOnlySpan<int> slots)
        {
            // Clear the flags first. A slot that is already clear is either not allocated or listed twice; in that
            // case restore the flags cleared so far, so a bad call leaves the pool unchanged.
            for (int i = 0; i < slots.Length; i++)
            {
                int slot = slots[i];
                if (!IsAllocated(slot))
                {
                    for (int j = 0; j < i; j++)
                        allocated[slots[j]] = true;
                    throw new ArgumentException($"slot {slot} is not allocated or listed twice", nameof(slots));
                }
                allocated[slot] = false;
            }

            for (int i = 0; i < slots.Length; i++)
                freeSlots[freeCount++] = slots[i];

            if (slots.Length > 0)
                version++;
        }

        /// <summary>Writes all allocated slots in ascending order and returns how many there are.</summary>
        public int CopyAllocatedSlots(int[] destination)
        {
            if (destination == null)
                throw new ArgumentNullException(nameof(destination));
            if (destination.Length < Count)
                throw new ArgumentException("destination is too small", nameof(destination));

            int n = 0;
            for (int slot = 0; slot < allocated.Length; slot++)
            {
                if (allocated[slot])
                    destination[n++] = slot;
            }
            return n;
        }
    }
}
