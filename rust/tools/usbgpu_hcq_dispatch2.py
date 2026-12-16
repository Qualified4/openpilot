"""Data-only lowering of the pinned persistent-buffer HCQ host ABI.

Nested LINEAR (and, since tinygrad 9ae5c0bd, PROGRAM) calls are statically
inlined with a fresh parameter/local scope. 9ae5c0bd also packs the host
program's arguments into one `args` word array read through REFPARAM. Words
are renumbered (unused call arguments get none), while each REFPARAM keeps the
call argument's slot and name; it lowers to the VM's argument slot, which the
host fills in call-argument order.
The Rust VM owns all memory and still polls its deadline before every operation.
"""
from usbgpu_hcq_data import ArtifactError, Record, record, state
from usbgpu_hcq_dispatch import dtype, sources

VOID = (-1, 0, 'void', None)
U64 = (8, 64, 'u64', 'Q')
NATIVE_CALLS = {'libusb_control_transfer': ('control', 8), 'libusb_bulk_transfer': ('bulk', 6),
                'clock_gettime': (None, 2)}


class PackedArguments:
  """The 9ae5c0bd host `args` word array, its u64 view, or one indexed word."""
  def __init__(self, word=None):
    self.word = word


def scalar_parameter(node):
  return record(state(node.arguments[2])['addrspace'], '.AddrSpace').arguments == (4,)


def count(node):
  values = sources(node)
  if len(values) != 1 or sources(values[0]) or values[0].arguments[2] is None:
    raise ArtifactError('HCQ buffer needs one constant extent')
  value = values[0].arguments[2]
  if type(value) is not int or value < 0:
    raise ArtifactError('HCQ buffer extent is not a nonnegative integer')
  return value


class Lowerer:
  def __init__(self, artifact, call_arguments=None):
    self.artifact = artifact
    self.call_arguments = call_arguments
    self.nodes, self.types, self.pointers, self.parameters = [], [], [], []
    self.slots = {}
    self.words = {}

  def parameter(self, slot, name, size):
    """One parameter per top-level slot; a pointer extent wins over a word read."""
    known = self.slots.get(slot)
    if known is None:
      self.slots[slot] = {'slot': slot, 'name': name, 'bytes': size}
      self.parameters.append(self.slots[slot])
    elif size > known['bytes']:
      known.update(name=name, bytes=size)

  def check_argument(self, slot, name):
    """Argument k must exist; a named REFPARAM `<tag>_<k>` must name its tag."""
    if self.call_arguments is None:
      return
    if slot >= len(self.call_arguments):
      raise ArtifactError('HCQ packed argument beyond the call')
    target = self.call_arguments[slot]
    if name is None or self.artifact.op(target) not in {'ALLOC','EXTERN','BUFFER','PARAM'}:
      return
    tag = state(target.arguments[2])['name']
    if tag is not None and name != f'{tag}_{slot}':
      raise ArtifactError(f'HCQ REFPARAM {name} does not match call argument {slot} ({tag})')

  def packed_word(self, node):
    """k for LOAD(INDEX(BITCAST<u64>(PARAM args), CAST(CONST k))), else None."""
    op = self.artifact.op
    if op(node) != 'LOAD' or len(sources(node)) != 1 or op(sources(node)[0]) != 'INDEX':
      return None
    base, index = sources(sources(node)[0])
    while op(index) == 'CAST':
      index = sources(index)[0]
    if op(base) != 'BITCAST' or dtype(base.arguments[2]) != U64 or op(index) != 'CONST':
      return None
    param = sources(base)[0]
    if op(param) != 'PARAM' or state(param.arguments[2])['name'] != 'args':
      return None
    word = index.arguments[2]
    if type(word) is not int or word < 0:
      raise ArtifactError('HCQ packed argument index')
    return word

  def emit(self, operation, src, scalar, pointer=False):
    index = len(self.nodes)
    if index >= 65536:
      raise ArtifactError('HCQ flattened dispatcher node limit')
    self.nodes.append({'op': operation, 'src': src, 'bits': scalar[1],
                       'signed': scalar[3] in {'b', 'h', 'i', 'q'}, 'pointer': pointer})
    self.types.append(scalar)
    self.pointers.append(pointer)
    return index

  def map_words(self, linear):
    """word -> call argument slot, from the REFPARAMs; both orders must agree."""
    for node in sources(linear):
      if self.artifact.op(node) != 'REFPARAM':
        continue
      operands, info = sources(node), state(node.arguments[2])
      word = self.packed_word(operands[1]) if len(operands) == 2 else None
      if word is None or type(info['slot']) is not int or self.words.get(word, info['slot']) != info['slot']:
        raise ArtifactError('HCQ REFPARAM does not read one packed argument word')
      self.words[word] = info['slot']
    pairs = sorted(self.words.items())
    if any(a[1] - a[0] > b[1] - b[0] or a[1] >= b[1] for a, b in zip(pairs, pairs[1:])):
      raise ArtifactError('HCQ packed argument words are not in call-argument order')
    # Words read only as scalars: the skipped (unused) call arguments must all
    # be accounted for by the REFPARAM words, which then fixes every word.
    params = [n for n in sources(linear) if self.artifact.op(n) == 'PARAM' and state(n.arguments[2])['name'] == 'args']
    if self.call_arguments is None or not pairs or len(params) != 1:
      return
    words = count(params[0]) // 8
    skipped = pairs[-1][1] - pairs[-1][0]
    if skipped != len(self.call_arguments) - words:
      raise ArtifactError('HCQ packed argument words leave a scalar slot ambiguous')
    for word in range(pairs[-1][0] + 1, words):
      self.words[word] = word + skipped
    for (w1, s1), (w2, s2) in zip(pairs, pairs[1:]):
      if s2 - s1 == w2 - w1:
        for word in range(w1 + 1, w2):
          self.words[word] = s1 + word - w1
    if pairs[0][1] == pairs[0][0]:
      for word in range(pairs[0][0]):
        self.words[word] = word

  def body(self, linear, arguments=None, depth=0):
    if depth > 16:
      raise ArtifactError('HCQ nested call depth limit')
    if arguments is None:
      self.map_words(linear)
    ids = {}
    def value(node):
      if id(node) in ids:
        return ids[id(node)]
      op, arg = self.artifact.op(node), node.arguments[2]
      operands = sources(node)
      if op == 'PARAM' and arguments is None and state(arg)['name'] == 'args':
        # Words are read only through packed_word/REFPARAM below.
        ids[id(node)] = PackedArguments()
        return ids[id(node)]
      if op == 'REFPARAM':
        # 9ae5c0bd: src=(CONST extent, LOAD args[k]) is a typed pointer to
        # the call's argument k (the slot it names).
        info = state(arg)
        if arguments is not None or len(operands) != 2 or self.artifact.op(operands[0]) != 'CONST':
          raise ArtifactError('HCQ REFPARAM outside the host argument array')
        slot, extent = info['slot'], operands[0].arguments[2]
        if self.words.get(self.packed_word(operands[1])) != slot or type(extent) is not int or extent < 0:
          raise ArtifactError('HCQ REFPARAM does not read its own argument word')
        self.check_argument(slot, info['name'])
        scalar = dtype(info['dtype'])
        value(operands[1])
        result = self.emit({'kind': 'argument', 'slot': slot}, [], scalar, True)
        self.parameter(slot, info['name'] or f'arg_{slot}', extent * ((scalar[1]+7)//8))
        ids[id(node)] = result
        return result
      if op == 'PARAM':
        info = state(arg)
        scalar, pointer = dtype(info['dtype']), not scalar_parameter(node)
        slot = info['slot']
        if arguments is not None:
          if type(slot) is not int or slot < 0 or slot >= len(arguments):
            raise ArtifactError('HCQ nested parameter slot')
          result = arguments[slot]
          if self.types[result] != scalar or self.pointers[result] != pointer:
            raise ArtifactError('HCQ nested parameter type mismatch')
        else:
          result = self.emit({'kind': 'argument', 'slot': slot}, [], scalar, pointer)
          self.parameter(slot, info['name'] or f'arg_{slot}', count(node) * ((scalar[1]+7)//8) if pointer else 0)
        ids[id(node)] = result
        return result
      if op == 'CALL' and self.artifact.op(operands[0]) in {'LINEAR', 'PROGRAM'}:
        args = [value(n) for n in operands[1:]]
        if any(isinstance(a, PackedArguments) for a in args):
          raise ArtifactError('HCQ packed argument array passed to a call')
        body = operands[0] if self.artifact.op(operands[0]) == 'LINEAR' else sources(operands[0])[1]
        if self.artifact.op(body) != 'LINEAR':
          raise ArtifactError('HCQ nested program without a LINEAR body')
        self.body(body, args, depth+1)
        result = self.emit({'kind':'noop'}, [], VOID)
        ids[id(node)] = result
        return result
      if op == 'CALL' and self.artifact.op(operands[0]) in {'CUSTOM_FUNCTION', 'NATIVE'}:
        if self.artifact.op(operands[0]) == 'NATIVE':
          # 9ae5c0bd: NativeInfo.code names the C symbol; the body's PARAM
          # (slot -1) states the return dtype.
          name = state(operands[0].arguments[2])['code']
          returns = sources(operands[0])
          if len(returns) != 1 or self.artifact.op(returns[0]) != 'PARAM':
            raise ArtifactError('HCQ native call without a return type')
          info = {'dtype': state(returns[0].arguments[2])['dtype']}
          if name in NATIVE_CALLS and len(operands) - 1 != NATIVE_CALLS[name][1]:
            raise ArtifactError(f'HCQ native call arity: {name}')
        else:
          info = state(operands[0].arguments[2])
          name = info['name']
        args = [value(n) for n in operands[1:]]
        if name == 'clock_gettime':
          operation, src = {'kind':'clock_gettime'}, args
        elif name in {'libusb_control_transfer', 'libusb_bulk_transfer'}:
          token = 1 if name == 'libusb_control_transfer' else 2
          constant = self.emit({'kind':'constant','value':token}, [], (8,64,'u64','Q'))
          function = self.emit({'kind':'function','function':'control' if token == 1 else 'bulk'}, [constant], VOID)
          operation, src = {'kind':'call'}, [function]+args
        else:
          raise ArtifactError(f'unsupported HCQ custom call: {name}')
        result = self.emit(operation, src, dtype(info['dtype']))
        ids[id(node)] = result
        return result
      # Buffer extents, parameter dimensions, and call bodies are metadata,
      # not runtime dependencies. Avoid entering them in the containing scope.
      if op in {'CONST','BUFFER','BINARY','STACK','CUSTOM_FUNCTION','NATIVE','SOURCE','PROGRAM'}:
        src = []
      else:
        src = [value(n) for n in operands]
      packed = [s for s in src if isinstance(s, PackedArguments)]
      if packed:
        # Only BITCAST<u64>(args) -> INDEX k -> LOAD reaches the array.
        if op == 'BITCAST' and len(src) == 1 and dtype(arg) == U64 and packed[0].word is None:
          ids[id(node)] = packed[0]
        elif op == 'INDEX' and len(src) == 2 and src[0] is packed[0] and packed[0].word is None:
          index = operands[1]
          while self.artifact.op(index) == 'CAST':
            index = sources(index)[0]
          if self.artifact.op(index) != 'CONST' or type(index.arguments[2]) is not int:
            raise ArtifactError('HCQ packed argument index is not constant')
          ids[id(node)] = PackedArguments(index.arguments[2])
        elif op == 'LOAD' and len(src) == 1 and packed[0].word is not None:
          if packed[0].word not in self.words:
            raise ArtifactError('HCQ packed argument word without a REFPARAM slot')
          slot = self.words[packed[0].word]
          self.check_argument(slot, None)
          ids[id(node)] = self.emit({'kind': 'argument', 'slot': slot}, [], U64)
          self.parameter(slot, f'arg_{slot}', 0)
        else:
          raise ArtifactError(f'unsupported use of the HCQ packed arguments: {op}')
        return ids[id(node)]
      pointer = op == 'BUFFER' or op in {'INDEX','SHRINK','AFTER','BITCAST'} and self.pointers[src[0]]
      if op == 'BUFFER': scalar = dtype(state(arg)['dtype'])
      elif op in {'CAST','BITCAST'}: scalar = dtype(arg)
      elif op in {'CMPLT','CMPNE','CMPEQ'}: scalar = (0,1,'bool','?')
      elif op == 'CONST':
        if not isinstance(arg,int): raise ArtifactError('HCQ host constant is not integer')
        scalar = (0,1,'bool','?') if isinstance(arg,bool) else (0,64,'weakint','q')
      elif op in {'INDEX','SHRINK','AFTER','LOAD','RANGE','SHR','SHL','NEG','END'}: scalar = self.types[src[0]]
      elif op == 'STORE': scalar = self.types[src[1]]
      elif op in {'ADD','SUB','MUL','AND','OR','XOR','CDIV','TRUNCDIV'}: scalar = max((self.types[s] for s in src), key=lambda t:t[0])
      elif op == 'WHERE': scalar = max((self.types[s] for s in src[1:]), key=lambda t:t[0])
      elif op in {'IF','ENDIF','BACKEDGE','SINK','BARRIER','NOOP','STACK','SOURCE','PROGRAM','NATIVE'}: scalar = VOID
      elif op == 'BINARY': scalar, pointer = (2,8,'u8','B'), True
      else: raise ArtifactError(f'unsupported HCQ persistent dispatcher operation: {op}')
      operation = {'kind': {'CONST':'constant','BUFFER':'local','INDEX':'index','SHRINK':'index',
                   'CMPLT':'less','CMPNE':'not_equal','CMPEQ':'equal','BACKEDGE':'end',
                   'SINK':'noop','BARRIER':'noop','NOOP':'noop','STACK':'noop','BINARY':'data',
                   'SOURCE':'noop','PROGRAM':'noop','NATIVE':'noop','TRUNCDIV':'cdiv'}.get(op,op.lower())}
      if op == 'CONST': operation['value'] = int(arg) & ((1<<64)-1)
      elif op == 'BUFFER': operation['bytes'] = count(node) * ((scalar[1]+7)//8)
      elif op == 'BINARY':
        if not isinstance(arg,bytes): raise ArtifactError('HCQ inline binary must be bytes')
        operation['bytes'] = list(arg)
      elif op in {'INDEX','SHRINK'}: operation['stride'] = (self.types[src[0]][1]+7)//8
      elif op == 'IF': src = src[:1]
      result = self.emit(operation,src,scalar,pointer)
      ids[id(node)] = result
      return result
    for node in sources(linear):
      value(node)


def dispatcher(artifact, program, call_arguments=None):
  lowerer = Lowerer(artifact, call_arguments)
  lowerer.body(sources(program)[1])
  return lowerer.nodes, lowerer.parameters
