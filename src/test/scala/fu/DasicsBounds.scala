// See README.md for license details.
package futest

import chisel3._
import chisel3.util.Valid
import chiseltest._
import chipsalliance.rocketchip.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import top.MinimalConfig
import xiangshan.{DistributedCSRIO, XSCoreParamsKey, XSModule, XSTileKey}
import xiangshan.backend.fu._

class DasicsBoundsHarness(implicit p: Parameters) extends XSModule {
  val io = IO(new Bundle {
    val csr = Flipped(new DistributedCSRIO)
    val mode = Input(UInt(2.W))
    val request = Flipped(Valid(new DasicsReqBundle))
    val source = Input(UInt(VAddrBits.W))
    val target = Input(UInt(VAddrBits.W))
    val memoryFault = Output(UInt(3.W))
    val jumpFault = Output(UInt(3.W))
    val untrusted = Output(Bool())
  })

  val memory = Module(new MemDasics)
  val checker = Module(new DasicsMemChecker)
  val branch = Module(new DasicsBranchChecker)
  val tagger = Module(new DasicsTagger)
  memory.io.distribute_csr := io.csr
  checker.io.mode := io.mode
  checker.io.resource := memory.io.entries
  checker.io.mainCfg := memory.io.mainCfg
  checker.io.req := io.request
  io.memoryFault := checker.io.resp.dasics_fault

  branch.io.distribute_csr := io.csr
  branch.io.mode := io.mode
  branch.io.valid := true.B
  branch.io.lastBranch := io.source
  branch.io.target := io.target
  io.jumpFault := branch.io.resp.dasics_fault

  tagger.io.distribute_csr := io.csr
  tagger.io.mode := io.mode
  tagger.io.addr := io.source
  io.untrusted := tagger.io.notTrusted.head
}

class DasicsBoundsTest extends AnyFlatSpec with ChiselScalatestTester {
  private val base = new MinimalConfig(1)
  private implicit val p: Parameters = base.alterPartial {
    case XSCoreParamsKey => base(XSTileKey).head
  }

  for (mode <- Seq(0, 1)) {
    val privilege = if (mode == 1) "S" else "U"
    it should s"apply byte data, halfword jump and 8-byte main bounds in $privilege mode" in {
      test(new DasicsBoundsHarness) { dut =>
        val io = dut.io
        io.mode.poke(mode.U)
        def write(addr: Int, value: BigInt): Unit = {
          io.csr.w.bits.addr.poke(addr.U)
          io.csr.w.bits.data.poke(value.U)
          io.csr.w.valid.poke(true.B)
          dut.clock.step()
          io.csr.w.valid.poke(false.B)
          dut.clock.step() // Distributed CSR writes are registered.
        }
        def access(addr: BigInt, size: Int, op: UInt, fault: Int,
                   atomic: Boolean = false, block: Boolean = false): Unit = {
          val req = io.request.bits
          req.addr.poke(addr.U)
          req.size.poke(size.U)
          req.operation.poke(op)
          req.inUntrustedZone.poke(true.B)
          req.atomics.poke(atomic.B)
          req.cacheBlock.poke(block.B)
          req.cboManage.poke(false.B)
          io.request.valid.poke(true.B)
          dut.clock.step()
          io.memoryFault.expect(fault.U)
          io.request.valid.poke(false.B)
        }
        write(0xbc0, if (mode == 1) 1 else 2)
        write(0x880, 11)
        write(0x890, 0x1003)
        write(0x891, 0x100b)
        for (offset <- 0 until 16; size <- 0 to 3) {
          val allowed = offset >= 3 && offset + (1 << size) <= 11
          access(0x1000 + offset, size, DasicsOp.read, if (allowed) 0 else 2)
          access(0x1000 + offset, size, DasicsOp.write, if (allowed) 0 else 3)
        }
        access(0x1004, 2, DasicsOp.amo, 0, atomic = true)
        access(0x1008, 2, DasicsOp.amo, 3, atomic = true)
        write(0x892, 0x100b)
        write(0x893, 0x1010)
        write(0x880, 0xbb)
        access(0x1008, 3, DasicsOp.read, 2) // Cannot join adjacent grants.
        write(0x880, 11)
        write(0x890, 0x1000)
        write(0x891, 0x103f)
        access(0x1001, 3, DasicsOp.write, 3, block = true)
        write(0x891, 0x1040)
        access(0x103f, 3, DasicsOp.write, 0, block = true)
        write(0x890, 0x1001)
        access(0x103f, 3, DasicsOp.write, 3, block = true)
        write(0x891, 0x1001)
        access(0x1001, 0, DasicsOp.read, 2)
        write(0x891, 0x1000)
        access(0x1001, 0, DasicsOp.read, 2)

        // Only bit zero is ignored for jump bounds. The active target
        // interval [0x2002, 0x2006) lies inside a single main-zone grain.
        val main = if (mode == 1) 0xbc2 else 0x9e2
        write(main, 0x3007)
        write(main + 1, 0x3010)
        write(0x8c0, 0x2003)
        write(0x8c1, 0x2007)
        write(0x8c8, 1)
        io.source.poke(0x4000.U)
        io.untrusted.expect(true.B)
        for (offset <- 0 to 6 by 2) {
          io.target.poke((0x2000 + offset).U)
          io.jumpFault.expect((if (offset == 2 || offset == 4) 0 else 4).U)
        }
        for (pc <- Seq(0x2ffe, 0x3000, 0x3006, 0x300e, 0x3010, 0x3016, 0x3018)) {
          val trusted = pc >= 0x3000 && pc < (if (mode == 1) 0x3010 else 0x3018)
          io.source.poke(pc.U)
          io.untrusted.expect((!trusted).B)
          io.jumpFault.expect((if (trusted) 0 else 4).U)
        }
      }
    }
  }
}
