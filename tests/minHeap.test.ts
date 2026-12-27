import { describe, expect, it } from 'vitest';
import { MinHeap } from '../src/core/structures/minHeap';

describe('MinHeap', () => {
  it('pops elements in ascending order including duplicates', () => {
    const heap = new MinHeap<number>((a, b) => a - b);
    const values = [7, 2, 9, 2, 0, 5, 5, 1, 8, -3];
    for (const v of values) {
      heap.push(v);
    }
    expect(heap.size).toBe(values.length);
    expect(heap.peek()).toBe(-3);

    const out: number[] = [];
    while (!heap.isEmpty()) {
      out.push(heap.pop() as number);
    }
    expect(out).toEqual([...values].sort((a, b) => a - b));
    expect(heap.size).toBe(0);
    expect(heap.pop()).toBeUndefined();
  });

  it('supports custom object comparators and clear()', () => {
    const heap = new MinHeap<{ key: number; id: string }>((a, b) => a.key - b.key);
    heap.push({ key: 10, id: 'a' });
    heap.push({ key: 3, id: 'b' });
    heap.push({ key: 6, id: 'c' });

    expect(heap.peek()?.id).toBe('b');
    heap.clear();
    expect(heap.isEmpty()).toBe(true);
    expect(heap.size).toBe(0);
  });
});
