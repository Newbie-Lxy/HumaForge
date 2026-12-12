"""Minimal NVML inventory using the installed driver, no added dependency.

Uses the versioned v2 process ABI (PID, memory, GPU/compute instance IDs).
Both compute and graphics processes are included; querying all nvidia-smi XML
fields on this shared driver can take a minute and stall unrelated CPU admission.
"""
import ctypes as c


def query():
    lib=c.CDLL('libnvidia-ml.so.1')
    def check(code):
        if code: raise RuntimeError('NVML status '+str(code))
    class Memory(c.Structure):
        _fields_=[('total',c.c_ulonglong),('free',c.c_ulonglong),('used',c.c_ulonglong)]
    class Process(c.Structure):
        _fields_=[('pid',c.c_uint),('usedGpuMemory',c.c_ulonglong),('gpuInstanceId',c.c_uint),('computeInstanceId',c.c_uint)]
    check(lib.nvmlInit_v2())
    try:
        count=c.c_uint();check(lib.nvmlDeviceGetCount_v2(c.byref(count)));result=[]
        for index in range(count.value):
            handle=c.c_void_p();check(lib.nvmlDeviceGetHandleByIndex_v2(c.c_uint(index),c.byref(handle)))
            uuid=c.create_string_buffer(96);check(lib.nvmlDeviceGetUUID(handle,uuid,c.c_uint(len(uuid))))
            mem=Memory();check(lib.nvmlDeviceGetMemoryInfo(handle,c.byref(mem)))
            item={'index':str(index),'uuid':uuid.value.decode(),'memory.free':str(mem.free//2**20),
                  'memory.total':str(mem.total//2**20),'processes':[]}
            for kind,name in [('C','nvmlDeviceGetComputeRunningProcesses_v2'),('G','nvmlDeviceGetGraphicsRunningProcesses_v2')]:
                fn=getattr(lib,name); n=c.c_uint(256);array=(Process*256)()
                check(fn(handle,c.byref(n),array))
                for proc in array[:n.value]:
                    item['processes'].append(dict(pid=str(proc.pid),type=kind,memory=str(proc.usedGpuMemory//2**20)+' MiB'))
            result.append(item)
        return result
    finally: lib.nvmlShutdown()
