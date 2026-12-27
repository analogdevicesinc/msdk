/**
 * @file flc.h
 * @brief      Flash Controler driver.
 * @details    This driver can be used to operate on the embedded flash memory.
 */
/******************************************************************************
 *
 * Copyright (C) 2022-2023 Maxim Integrated Products, Inc. (now owned by 
 * Analog Devices, Inc.),
 * Copyright (C) 2023-2026 Analog Devices, Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 ******************************************************************************/

/* **** Includes **** */
#include <string.h>
#include "mxc_device.h"
#include "mxc_assert.h"
#include "mxc_sys.h"
#include "flc.h"
#include "flc_reva.h"
#include "flc_common.h"
#include "trimsir_regs.h" // For BB_SIR2 (ECC) register.
#include "mcr_regs.h" // For ECCEN registers.

/* Line buffer size in bytes */
#define MXC_FLC_LINE_BUFFER_SIZE 32
#define MXC_FLC_LINE_BUFFER_MASK (MXC_FLC_LINE_BUFFER_SIZE - 1)

//******************************************************************************
void MXC_FLC_ME21_Flash_Operation(void)
{
    /*
    This function should be called after modifying the contents of flash memory.
    It flushes the instruction caches and line fill buffer.
    
    It should be called _afterwards_ because after flash is modified the cache
    may contain instructions that may no longer be valid.  _Before_ the
    flash modifications the ICC may contain relevant cached instructions related to 
    the incoming flash instructions (especially relevant in the case of external memory),
    and these instructions will be valid up until the point that the modifications are made.
    
    The line fill buffer is a FLC-related buffer that also may no longer be valid.
    It's flushed by reading 2 pages of flash.
    */

    /* Flush all instruction caches */
    MXC_GCR->sysctrl |= MXC_F_GCR_SYSCTRL_ICC0_FLUSH;

    /* Wait for flush to complete */
    while (MXC_GCR->sysctrl & MXC_F_GCR_SYSCTRL_ICC0_FLUSH) {}

    // Clear the line fill buffer by reading 2 pages from flash
    volatile uint32_t *line_addr;
    volatile uint32_t __unused line; // __unused attribute removes warning
    line_addr = (uint32_t *)(MXC_FLASH_MEM_BASE);
    line = *line_addr;
    line_addr = (uint32_t *)(MXC_FLASH_MEM_BASE + MXC_FLASH_PAGE_SIZE);
    line = *line_addr;
}

//******************************************************************************
int MXC_FLC_ME21_GetByAddress(mxc_flc_regs_t **flc, uint32_t addr)
{
    if ((addr >= MXC_FLASH_MEM_BASE) && (addr < (MXC_FLASH_MEM_BASE + MXC_FLASH_MEM_SIZE))) {
        *flc = MXC_FLC0;
    } else if ((addr >= MXC_FLASH1_MEM_BASE) &&
               (addr < (MXC_FLASH1_MEM_BASE + MXC_FLASH_MEM_SIZE))) {
        *flc = MXC_FLC1;
    } else if ((addr >= MXC_INFO_MEM_BASE) && (addr < (MXC_INFO_MEM_BASE + MXC_INFO_MEM_SIZE))) {
        *flc = MXC_FLC0;
    } else if ((addr >= MXC_INFO1_MEM_BASE) && (addr < (MXC_INFO1_MEM_BASE + MXC_INFO_MEM_SIZE))) {
        *flc = MXC_FLC1;
    } else {
        return E_BAD_PARAM;
    }

    return E_NO_ERROR;
}

//******************************************************************************
int MXC_FLC_ME21_GetPhysicalAddress(uint32_t addr, uint32_t *result)
{
    if ((addr >= MXC_FLASH0_MEM_BASE) && (addr < (MXC_FLASH0_MEM_BASE + MXC_FLASH_MEM_SIZE))) {
        *result = addr & (MXC_FLASH_MEM_SIZE - 1);
    } else if ((addr >= MXC_INFO_MEM_BASE) && (addr < (MXC_INFO_MEM_BASE + MXC_INFO_MEM_SIZE))) {
        *result = (addr & (MXC_INFO_MEM_SIZE - 1)) + MXC_FLASH_MEM_SIZE;
    } else if ((addr >= MXC_FLASH1_MEM_BASE) &&
               (addr < (MXC_FLASH1_MEM_BASE + MXC_FLASH_MEM_SIZE))) {
        *result = addr & (MXC_FLASH_MEM_SIZE - 1);
    } else if ((addr >= MXC_INFO1_MEM_BASE) && (addr < (MXC_INFO1_MEM_BASE + MXC_INFO_MEM_SIZE))) {
        *result = ((addr - MXC_INFO_MEM_SIZE) & (MXC_INFO_MEM_SIZE - 1)) + MXC_FLASH_MEM_SIZE;
    } else {
        return E_BAD_PARAM;
    }

    return E_NO_ERROR;
}

//******************************************************************************
int MXC_FLC_Init(void)
{
    return E_NO_ERROR;
}

//******************************************************************************
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
int MXC_FLC_Busy(void)
{
    return MXC_FLC_RevA_Busy();
}

//******************************************************************************
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
int MXC_FLC_PageErase(uint32_t address)
{
    int err;
    uint32_t addr;
    mxc_flc_regs_t *flc = NULL;

    // Get FLC Instance
    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) {
        return err;
    }

    if ((err = MXC_FLC_ME21_GetPhysicalAddress(address, &addr)) < E_NO_ERROR) {
        return err;
    }

    err = MXC_FLC_RevA_PageErase((mxc_flc_reva_regs_t *)flc, addr);

    // Flush the cache
    MXC_FLC_ME21_Flash_Operation();

    return err;
}

//******************************************************************************
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
// make sure to disable ICC with ICC_Disable(); before Running this function
int MXC_FLC_Write128(uint32_t address, uint32_t *data)
{
    int err;
    mxc_flc_regs_t *flc = NULL;
    uint32_t addr;

    // Address checked if it is 128-bit aligned
    if (address & 0xF) {
        return E_BAD_PARAM;
    }

    // Get FLC Instance
    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) {
        return err;
    }

    if ((err = MXC_FLC_ME21_GetPhysicalAddress(address, &addr)) < E_NO_ERROR) {
        return err;
    }

    err = MXC_FLC_RevA_Write128((mxc_flc_reva_regs_t *)flc, addr, data);

    // Flush the cache
    MXC_FLC_ME21_Flash_Operation();

    if ((err = MXC_FLC_Com_VerifyData(address, 4, data)) != E_NO_ERROR) {
        return err;
    }

    return E_NO_ERROR;
}

//******************************************************************************
int MXC_FLC_Write32(uint32_t address, uint32_t data)
{
    uint32_t addr, aligned;
    int err;
    mxc_flc_regs_t *flc = NULL;

    // Address checked if it is byte addressable
    if (address & 0x3) {
        return E_BAD_PARAM;
    }

    // Align address to 128-bit word
    aligned = address & 0xfffffff0;

    // Get FLC Instance
    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) {
        return err;
    }

    if ((err = MXC_FLC_ME21_GetPhysicalAddress(aligned, &addr)) < E_NO_ERROR) {
        return err;
    }

    // Ensure ECC is disabled for the respective flash bank
    if (address < MXC_FLASH0_MEM_BASE + MXC_FLASH_MEM_SIZE) {
        if (MXC_TRIMSIR->bb_sir2 & MXC_F_TRIMSIR_BB_SIR2_FL0ECCEN) {
            return E_BAD_STATE;
        }
    } else if (address < MXC_FLASH1_MEM_BASE + MXC_FLASH_MEM_SIZE) {
        if (MXC_TRIMSIR->bb_sir2 & MXC_F_TRIMSIR_BB_SIR2_FL1ECCEN) {
            return E_BAD_STATE;
        }
    }

    err = MXC_FLC_RevA_Write32Using128((mxc_flc_reva_regs_t *)flc, address, data, addr);

    // Flush the cache
    MXC_FLC_ME21_Flash_Operation();

    return err;
}

//******************************************************************************
int MXC_FLC_MassErase(void)
{
    int err, i;
    mxc_flc_regs_t *flc;

    for (i = 0; i < MXC_FLC_INSTANCES; i++) {
        flc = MXC_FLC_GET_FLC(i);
        err = MXC_FLC_RevA_MassErase((mxc_flc_reva_regs_t *)flc);

        if (err != E_NO_ERROR) {
            return err;
        }

        MXC_FLC_ME21_Flash_Operation();
    }

    return E_NO_ERROR;
}

//******************************************************************************
int MXC_FLC_UnlockInfoBlock(uint32_t address)
{
    return E_NOT_SUPPORTED;
}

//******************************************************************************
int MXC_FLC_LockInfoBlock(uint32_t address)
{
    int err;
    mxc_flc_regs_t *flc;

    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) {
        return err;
    }

    return MXC_FLC_RevA_LockInfoBlock((mxc_flc_reva_regs_t *)flc, address);
}

//******************************************************************************
int MXC_FLC_Write(uint32_t address, uint32_t length, uint32_t *buffer)
{
    return MXC_FLC_Com_Write(address, length, buffer);
}

/* Using memcpy could cause the CPU to fetch instructions from the flash,
 * which will then update ECC data and flags. To avoid that, an in-RAM
 * version of memcpy is declared here.
 */
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
static void MXC_FLC_MemCopy(uint8_t *dest, uint8_t *src, int len)
{
    for (int i = 0; i < len; i++) {
        dest[i] = src[i];
    }
}

/* Using memcpy could cause the CPU to fetch instructions from the flash,
 * which will then update ECC data and flags. To avoid that, an in-RAM
 * version of memcpy is declared here.
 */
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
static void MXC_FLC_MemCopy32(uint32_t *dest, uint32_t *src, int len)
{
    for (int i = 0; i < len; i++) {
        dest[i] = src[i];
    }
}

#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
int MXC_FLC_ReadAligned32(uint32_t address, void *buffer)
{
    uint32_t eccdata;
    uint16_t ecc_odd, ecc_even;
    uint8_t *buf = buffer;
    mxc_flc_regs_t *flc = NULL;
    uint32_t ecc_flag;
    int ret;

    /* Align the address to 32 bytes */
    uint32_t aligned = address & (~MXC_FLC_LINE_BUFFER_MASK);

    if ((ret = MXC_FLC_ME21_GetByAddress(&flc, aligned)) != E_NO_ERROR) {
        return ret;
    }

    if (flc == MXC_FLC0) {
        ecc_flag = MXC_F_GCR_ECCERR_FLASH0;
    } else if (flc == MXC_FLC1) {
        ecc_flag = MXC_F_GCR_ECCERR_FLASH1;
    } else {
        return E_BAD_PARAM;
    }

    /* Do not use built-in memcpy, we do not want to jump to a flash section */
    MXC_FLC_MemCopy32((uint32_t *)buffer, (uint32_t *)aligned, (MXC_FLC_LINE_BUFFER_SIZE >> 2));

    if (MXC_GCR->eccerr & ecc_flag) {
        /* Get the ECC data */
        eccdata = flc->eccdata;
        /* Clear the ECC error */
        MXC_GCR->eccerr = ecc_flag;

        if (MXC_GCR->eccced & ecc_flag) {
            /* Clear the ECC correctable error */
            MXC_GCR->eccced = ecc_flag;
        } else {
            return E_BAD_STATE;
        }

        /* Get the ECC odd and even */
        ecc_odd = (uint16_t)((eccdata >> 16) & 0x1FF);
        ecc_even = (uint16_t)(eccdata & 0x1FF);

        /* Check if the line is unwritten and correct the ECC flip if necessary */
        if (ecc_even == 0x1FF) {
            for (int i = 0; i < (MXC_FLC_LINE_BUFFER_SIZE / 2); i++) {
                if ((i == (MXC_FLC_LINE_BUFFER_SIZE / 2) - 1) && (buf[i] == 0xFD)) {
                    buf[(MXC_FLC_LINE_BUFFER_SIZE / 2) - 1] = 0xFF;
                } else if (buf[i] != 0xFF) {
                    break;
                }
            }
        }

        /* Check if the line is unwritten and correct the ECC flip if necessary */
        if (ecc_odd == 0x1FF) {
            for (int i = (MXC_FLC_LINE_BUFFER_SIZE / 2); i < MXC_FLC_LINE_BUFFER_SIZE; i++) {
                if ((i == (MXC_FLC_LINE_BUFFER_SIZE - 1)) && (buf[i] == 0xFD)) {
                    buf[MXC_FLC_LINE_BUFFER_SIZE - 1] = 0xFF;
                } else if (buf[i] != 0xFF) {
                    break;
                }
            }
        }
    }

    return E_SUCCESS;
}

//******************************************************************************
#if IAR_PRAGMAS
#pragma section = ".flashprog"
#else
__attribute__((section(".flashprog")))
#endif
int MXC_FLC_ReadECC(uint32_t address, void *buffer, int len)
{
    int ret;
    uint8_t buf[MXC_FLC_LINE_BUFFER_SIZE];
    /* Bytes to read before next 32-byte aligned address */
    uint8_t bytes_to_align;
    uint8_t *ptr = buffer;

    /* Align the read to 32-byte address boundary */
    if (address & MXC_FLC_LINE_BUFFER_MASK) {
        ret = MXC_FLC_ReadAligned32(address, buf);
        if (ret != E_SUCCESS) {
            return ret;
        }

        bytes_to_align = (address & ~MXC_FLC_LINE_BUFFER_MASK) + MXC_FLC_LINE_BUFFER_SIZE - address;
        bytes_to_align = (len < bytes_to_align) ? len : bytes_to_align;
        MXC_FLC_MemCopy(ptr, buf + (address & MXC_FLC_LINE_BUFFER_MASK), bytes_to_align);
        len -= bytes_to_align;
        address += bytes_to_align;
        ptr += bytes_to_align;
    }

    /* Read the data in chunks */
    while (len >= MXC_FLC_LINE_BUFFER_SIZE) {
        ret = MXC_FLC_ReadAligned32(address, buf);
        if (ret != E_SUCCESS) {
            return ret;
        }

        MXC_FLC_MemCopy32((uint32_t *)ptr, (uint32_t *)buf, MXC_FLC_LINE_BUFFER_SIZE >> 2);
        len -= MXC_FLC_LINE_BUFFER_SIZE;
        address += MXC_FLC_LINE_BUFFER_SIZE;
        ptr += MXC_FLC_LINE_BUFFER_SIZE;
    }

    /* Read the remaining bytes */
    if (len > 0) {
        ret = MXC_FLC_ReadAligned32(address, buf);
        if (ret != E_SUCCESS) {
            return ret;
        }

        MXC_FLC_MemCopy(ptr, buf, len);
    }

    return E_SUCCESS;
}

//******************************************************************************
void MXC_FLC_Read(int address, void *buffer, int len)
{
    MXC_FLC_Com_Read(address, buffer, len);
}

//******************************************************************************
int MXC_FLC_EnableInt(uint32_t flags)
{
    return MXC_FLC_RevA_EnableInt(flags);
}

//******************************************************************************
int MXC_FLC_DisableInt(uint32_t flags)
{
    return MXC_FLC_RevA_DisableInt(flags);
}

//******************************************************************************
int MXC_FLC_GetFlags(void)
{
    return MXC_FLC_RevA_GetFlags();
}

//******************************************************************************
int MXC_FLC_ClearFlags(uint32_t flags)
{
    return MXC_FLC_RevA_ClearFlags(flags);
}

//******************************************************************************
int MXC_FLC_BlockPageWrite(uint32_t address)
{
    int err;
    mxc_flc_regs_t *flc;

    if (address < MXC_FLASH0_MEM_BASE ||
        address > (MXC_FLASH1_MEM_BASE + MXC_FLASH_MEM_SIZE)) { // Check address valid
        return E_INVALID;
    }

    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) !=
        E_NO_ERROR) { // Get FLC to be able to pass correct base address
        return err;
    }

    switch (MXC_FLC_GET_IDX(flc)) {
    case 0:
        err = MXC_FLC_RevA_BlockPageWrite(address, MXC_FLASH0_MEM_BASE);
        break;
    case 1:
        err = MXC_FLC_RevA_BlockPageWrite(address, MXC_FLASH1_MEM_BASE);
        break;
    default:
        return E_INVALID;
    }

    return err;
}

//******************************************************************************
int MXC_FLC_BlockPageRead(uint32_t address)
{
    int err;
    mxc_flc_regs_t *flc;

    if (address < MXC_FLASH0_MEM_BASE ||
        address > (MXC_FLASH1_MEM_BASE + MXC_FLASH_MEM_SIZE)) { // Check address valid
        return E_INVALID;
    }

    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) !=
        E_NO_ERROR) { // Get FLC to be able to pass correct base address
        return err;
    }

    switch (MXC_FLC_GET_IDX(flc)) {
    case 0:
        err = MXC_FLC_RevA_BlockPageRead(address, MXC_FLASH0_MEM_BASE);
        break;
    case 1:
        err = MXC_FLC_RevA_BlockPageRead(address, MXC_FLASH1_MEM_BASE);
        break;
    default:
        return E_INVALID;
    }

    return err;
}

//******************************************************************************
volatile uint32_t *MXC_FLC_GetWELR(uint32_t address, uint32_t page_num)
{
    uint32_t reg_num;
    int err;
    reg_num = page_num >>
              5; // Divide by 32 to get WELR register number containing the page lock bit

    mxc_flc_regs_t *flc;
    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) { // Check address valid
        return NULL;
    }

    switch (reg_num) {
    case 0:
        return &(flc->welr0);
    case 1:
        return &(flc->welr1);
    }

    return NULL;
}

//******************************************************************************
volatile uint32_t *MXC_FLC_GetRLR(uint32_t address, uint32_t page_num)
{
    uint32_t reg_num;
    int err;
    reg_num = page_num >> 5; // Divide by 32 to get RLR register number containing the page lock bit

    mxc_flc_regs_t *flc;
    if ((err = MXC_FLC_ME21_GetByAddress(&flc, address)) != E_NO_ERROR) { // Check address valid
        return NULL;
    }

    switch (reg_num) {
    case 0:
        return &(flc->rlr0);
    case 1:
        return &(flc->rlr1);
    }

    return NULL;
}
