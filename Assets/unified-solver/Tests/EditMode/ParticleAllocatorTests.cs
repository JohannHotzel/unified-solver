using System;
using NUnit.Framework;

namespace UnifiedSolver.Tests
{
    public class ParticleAllocatorTests
    {
        [Test]
        public void FreshPool_AllocatesAscendingSlots()
        {
            var allocator = new ParticleAllocator(8);
            var slots = new int[3];

            Assert.That(allocator.TryAllocate(slots), Is.True);
            Assert.That(slots, Is.EqualTo(new[] { 0, 1, 2 }));
            Assert.That(allocator.Count, Is.EqualTo(3));
        }

        [Test]
        public void TooLargeRequest_AllocatesNothing()
        {
            var allocator = new ParticleAllocator(4);
            int version = allocator.Version;

            Assert.That(allocator.TryAllocate(new int[5]), Is.False);
            Assert.That(allocator.Count, Is.EqualTo(0));
            Assert.That(allocator.Version, Is.EqualTo(version));
        }

        [Test]
        public void FreedSlots_AreReused()
        {
            var allocator = new ParticleAllocator(4);
            var slots = new int[4];
            allocator.TryAllocate(slots);

            allocator.Free(new[] { 1, 3 });
            var again = new int[2];

            Assert.That(allocator.TryAllocate(again), Is.True);
            Assert.That(again, Is.EquivalentTo(new[] { 1, 3 }));
        }

        [Test]
        public void CopyAllocatedSlots_ReturnsAscendingSlots()
        {
            var allocator = new ParticleAllocator(6);
            allocator.TryAllocate(new int[6]);
            allocator.Free(new[] { 4, 0 });
            var active = new int[6];

            int n = allocator.CopyAllocatedSlots(active);

            Assert.That(n, Is.EqualTo(4));
            Assert.That(active[..n], Is.EqualTo(new[] { 1, 2, 3, 5 }));
        }

        [Test]
        public void InvalidFree_ThrowsAndLeavesPoolUnchanged()
        {
            var allocator = new ParticleAllocator(4);
            allocator.TryAllocate(new int[2]);
            int version = allocator.Version;

            Assert.Throws<ArgumentException>(() => allocator.Free(new[] { 0, 2 }));
            Assert.Throws<ArgumentException>(() => allocator.Free(new[] { 1, 1 }));

            Assert.That(allocator.Count, Is.EqualTo(2));
            Assert.That(allocator.IsAllocated(0) && allocator.IsAllocated(1), Is.True);
            Assert.That(allocator.Version, Is.EqualTo(version));
        }

        [Test]
        public void Version_ChangesOnAllocateAndFree()
        {
            var allocator = new ParticleAllocator(4);
            int v0 = allocator.Version;
            var slots = new int[1];

            allocator.TryAllocate(slots);
            int v1 = allocator.Version;
            allocator.Free(slots);

            Assert.That(v1, Is.Not.EqualTo(v0));
            Assert.That(allocator.Version, Is.Not.EqualTo(v1));
        }
    }

    public class ParticlePhaseTests
    {
        [Test]
        public void Make_PacksGroupAndFlags()
        {
            int phase = ParticlePhase.Make(42, ParticlePhase.SelfCollide | ParticlePhase.Fluid);

            Assert.That(ParticlePhase.Group(phase), Is.EqualTo(42));
            Assert.That(ParticlePhase.HasFlags(phase, ParticlePhase.SelfCollide), Is.True);
            Assert.That(ParticlePhase.HasFlags(phase, ParticlePhase.Fluid), Is.True);
        }

        [Test]
        public void Make_RejectsInvalidInput()
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => ParticlePhase.Make(-1));
            Assert.Throws<ArgumentOutOfRangeException>(() => ParticlePhase.Make(ParticlePhase.GroupMask + 1));
            Assert.Throws<ArgumentOutOfRangeException>(() => ParticlePhase.Make(0, 1 << 30));
        }
    }
}
