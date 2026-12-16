"""Persistent-buffer HCQ descriptor ABI. Artifact records remain inert data."""
from usbgpu_hcq_data import ArtifactError, PersistentBuffer, record, state, uop_tag
from usbgpu_hcq_dispatch import dtype, sources
from usbgpu_hcq_dispatch2 import count, dispatcher


class PersistentExporter:
  def __init__(self, legacy):
    self.legacy = legacy
    self.artifact = legacy.artifact
    self.legacy_width = legacy.width
    self.buffers, self.ids = [], {}
    self.blob_ids = {}
    # 9ae5c0bd: weights are unnamed EXTERNs at slot len(bindings)+i, bound to
    # the i-th realized BUFFER the CapturedJit carries.
    root = self.artifact.value
    captured = record(record(root['run'], '._TinyJit').arguments[1], '.CapturedJit')
    weights = captured.arguments[2] if len(captured.arguments) > 3 else ()
    self.weights = weights if isinstance(weights, tuple) else ()
    self.weight_base = len(root['input_specs']) + len(root['output_specs'])

  def weight(self, node):
    info = state(node.arguments[2])
    index = info['slot'] - self.weight_base if type(info['slot']) is int else -1
    if not 0 <= index < len(self.weights):
      raise ArtifactError('unnamed EXTERN is not a captured weight')
    buffer = self.weights[index]
    if self.artifact.op(buffer) != 'BUFFER' or not isinstance(state(buffer.arguments[2])['buffer'], PersistentBuffer):
      raise ArtifactError('captured weight is not a persistent BUFFER')
    if (dtype(state(buffer.arguments[2])['dtype']) != dtype(info['dtype'])
        or count(buffer) != count(node) or state(buffer.arguments[2])['device'] != info['device']):
      raise ArtifactError('EXTERN weight does not match its captured buffer')
    return buffer

  def width(self, node):
    if self.artifact.op(node) in {'ALLOC','BUFFER','PARAM','EXTERN'}:
      return (dtype(state(node.arguments[2])['dtype'])[1]+7)//8
    if self.artifact.op(node) in {'AFTER','RESHAPE'}:
      return self.width(sources(node)[0])
    if self.artifact.op(node) in {'OR','SHL','AND','CAST'}:
      return (dtype(node.arguments[2])[1]+7)//8 if self.artifact.op(node) == 'CAST' else 8
    return self.legacy_width(node)

  def view(self, node):
    op, src = self.artifact.op(node), sources(node)
    if op in {'AFTER','BITCAST','RESHAPE'}:
      return self.view(src[0])
    if op == 'SHRINK':
      view = self.view(src[0])
      view['offset'] += self.legacy.constant(src[1])*self.width(src[0])
      return view
    # EXTERN (9ae5c0bd): a runtime-owned buffer bound at the call site.
    if op not in {'ALLOC','BUFFER','EXTERN'}:
      raise ArtifactError(f'unsupported persistent static buffer view: {op}')
    if op == 'EXTERN' and uop_tag(node) is None:
      return self.view(self.weight(node))
    if id(node) not in self.ids:
      info = state(node.arguments[2])
      elements = count(node)
      size = elements*self.width(node)
      initial = info['buffer']
      if isinstance(initial,PersistentBuffer):
        key = (initial.offset,initial.size)
        if size != initial.size:
          raise ArtifactError('persistent allocation byte extent mismatch')
        if key in self.blob_ids:
          self.ids[id(node)] = self.blob_ids[key]
          return {'buffer':self.ids[id(node)],'offset':0}
        self.blob_ids[key] = len(self.buffers)
      spec = {} if info['spec'] is None else state(info['spec'])
      if spec.get('external_ptr') is not None:
        raise ArtifactError('external persistent buffer pointer')
      options = {k:spec.get(k,False) for k in ('host','cpu_access','uncached')}
      if not all(type(v) is bool for v in options.values()):
        raise ArtifactError('persistent buffer flags are not boolean')
      # Pinned AMDAllocator enables CPU access when USB has no copy queue.
      if info['device'] == 'AMD': options['cpu_access'] = True
      if op == 'EXTERN' and initial is not None:
        raise ArtifactError('EXTERN buffer carries initial data')
      self.ids[id(node)] = len(self.buffers)
      if initial is not None:
        if info['device'] != 'AMD':
          raise ArtifactError('persistent weight buffer is not AMD')
        buffer = {'kind':'allocation','bytes':size,'initial':self.artifact.blob(initial),**options}
      else:
        tag = uop_tag(node)
        # 9ae5c0bd leaves a model's intermediate AMD buffers unnamed: plain VRAM.
        if tag is None and op == 'ALLOC' and info['device'] == 'AMD':
          tag = 'usb_vram'
        tag = {'amd_usb_host':'usb_host','amd_ring_compute_0':'ring_compute_0',
               'amd_write_ptr_compute_0':'write_ptr_compute_0',
               'amd_doorbell_compute_0':'doorbell_compute_0',
               'amd_put_value_compute_0':'put_value_compute_0','amd_scratch':'scratch'}.get(tag,tag)
        if not isinstance(tag,str):
          raise ArtifactError(f'persistent allocation lacks owned device tag: {op} {info["device"]}')
        buffer = {'kind':'placeholder','tag':tag,'bytes':size,'elements':elements,
                  'device':info['device'],**options}
      self.buffers.append(buffer)
    return {'buffer':self.ids[id(node)],'offset':0}

  def expression(self,node):
    op,src = self.artifact.op(node),sources(node)
    if op == 'GETADDR':
      target = src[0]
      device = node.arguments[2]
      if device not in ('CPU',('AMD',),'AMD'):
        raise ArtifactError('persistent link address space')
      space = 'host' if device == 'CPU' else 'device'
      offset = 0
      while self.artifact.op(target) in {'BITCAST','AFTER','SHRINK'}:
        if self.artifact.op(target) == 'SHRINK':
          offset += self.legacy.constant(sources(target)[1])*self.width(sources(target)[0])
        target = sources(target)[0]
      if self.artifact.op(target) == 'PARAM':
        if type(state(target.arguments[2])['slot']) is not int:
          raise ArtifactError('model binding slot is not an integer')
        return {'kind':'binding','slot':state(target.arguments[2])['slot'],'offset':offset,'space':space}
      view = self.view(target)
      view['offset'] += offset
      return {'kind':'address','view':view,'space':space}
    if op == 'CONST':
      return {'kind':'constant','value':self.legacy.constant(node)}
    if op in {'ADD','SHR','OR','SHL','AND'}:
      return {'kind':op.lower(),'left':self.expression(src[0]),'right':self.expression(src[1])}
    if op in {'CAST','BITCAST','AFTER'}:
      return self.expression(src[0])
    if op == 'EXTERN' and state(node.arguments[2])['name'] == 'amd_waves':
      # 9ae5c0bd links ops_amd waves_for() as the GPU's scratch_waves.
      return {'kind':'device','value':'scratch_waves'}
    raise ArtifactError(f'unsupported persistent link value: {op}')

  def export(self):
    # Reuse the established shape/alias checks and patch traversal, replacing
    # only the serialized ABI methods. No artifact callable is executed.
    original = self.legacy
    original.view, original.width, original.expression = self.view,self.width,self.expression
    original.buffers, original.ids = self.buffers,self.ids
    return self
