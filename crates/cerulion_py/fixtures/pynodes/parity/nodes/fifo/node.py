import cerulion
from cerulion.msgs import Sample


@cerulion.node(trigger="inp")
class Fifo:
    inp = cerulion.input(Sample, consume="fifo")
    out = cerulion.output(Sample)

    def tick(self):
        self.out.value = self.inp.value
