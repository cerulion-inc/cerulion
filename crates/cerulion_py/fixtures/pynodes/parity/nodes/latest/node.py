import cerulion
from cerulion.msgs import Sample


@cerulion.node(trigger="inp")
class Latest:
    inp = cerulion.input(Sample, consume="latest")
    out = cerulion.output(Sample)

    def tick(self):
        self.out.value = self.inp.value
