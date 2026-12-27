import { describe, expect, it } from 'vitest';
import { SeededRandom } from '../src/core/structures/prng';

describe('SeededRandom', () => {
  it('generates identical sequences for the same seed', () => {
    const a = new SeededRandom(12345);
    const b = new SeededRandom(12345);
    for (let i = 0; i < 20; i++) {
      expect(a.next()).toBe(b.next());
    }
  });

  it('diverges for different seeds and stays within bounds', () => {
    const a = new SeededRandom(1);
    const b = new SeededRandom(2);
    expect(a.next()).not.toBe(b.next());

    for (let i = 0; i < 100; i++) {
      const val = a.next();
      expect(val).toBeGreaterThanOrEqual(0);
      expect(val).toBeLessThan(1);

      const ranged = a.range(5, 10);
      expect(ranged).toBeGreaterThanOrEqual(5);
      expect(ranged).toBeLessThan(10);

      const integer = a.int(2, 6);
      expect(integer).toBeGreaterThanOrEqual(2);
      expect(integer).toBeLessThanOrEqual(6);
      expect(Number.isInteger(integer)).toBe(true);
    }
  });
});
