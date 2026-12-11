import cerulion
from cerulion.msgs import Pair, Sample


@cerulion.node(unbounded_sync=True)
class Unbounded:
    left = cerulion.input(Sample, trigger=True)
    right = cerulion.input(Sample, trigger=True)
    out = cerulion.output(Pair)

    def tick(self):
        self.out.left = self.left.value
        self.out.right = self.right.value
