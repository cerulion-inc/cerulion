import cerulion
from cerulion.msgs import Sample


@cerulion.node(period_ms=100)
class Slow:
    out = cerulion.output(Sample)

    def init(self, ctx):
        self.n = 0

    def tick(self):
        self.n += 1
        self.out.value = self.n
