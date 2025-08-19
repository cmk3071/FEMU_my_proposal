#include "zns.h"
// #include "zftl.h"
#include <stdlib.h>
#include <time.h>
//#define FEMU_DEBUG_ZFTL

static void *ftl_thread(void *arg);

static inline struct ppa get_maptbl_ent(struct zns_ssd *zns, uint64_t lpn)
{
    return zns->maptbl[lpn];
}

static inline void set_maptbl_ent(struct zns_ssd *zns, uint64_t lpn, struct ppa *ppa)
{
    ftl_assert(lpn < zns->l2p_sz);
    zns->maptbl[lpn] = *ppa;
}

void zftl_init(FemuCtrl *n)
{
    struct zns_ssd *ssd = n->zns;

    qemu_thread_create(&ssd->ftl_thread, "FEMU-FTL-Thread", ftl_thread, n,
                       QEMU_THREAD_JOINABLE);

}

static inline struct zns_ch *get_ch(struct zns_ssd *zns, struct ppa *ppa)
{
    return &(zns->ch[ppa->g.ch]);
}

static inline struct zns_fc *get_fc(struct zns_ssd *zns, struct ppa *ppa)
{
    struct zns_ch *ch = get_ch(zns, ppa);
    return &(ch->fc[ppa->g.fc]);
}

static inline struct zns_plane *get_plane(struct zns_ssd *zns, struct ppa *ppa)
{
    struct zns_fc *fc = get_fc(zns, ppa);
    return &(fc->plane[ppa->g.pl]);
}

static inline struct zns_blk *get_blk(struct zns_ssd *zns, struct ppa *ppa)
{
    struct zns_plane *pl = get_plane(zns, ppa);
    return &(pl->blk[ppa->g.blk]);
}

static inline void check_addr(int a, int max)
{
   assert(a >= 0 && a < max);
}

inline uint32_t zns_zone_idx(NvmeNamespace *ns, uint64_t slba)
{
    FemuCtrl *n = ns->ctrl;

    return (n->zone_size_log2 > 0 ? slba >> n->zone_size_log2 : slba / n->zone_size);
}

inline NvmeZone *zns_get_zone_by_slba(NvmeNamespace *ns, uint64_t slba)
{
    FemuCtrl *n = ns->ctrl;
    uint32_t zone_idx = zns_zone_idx(ns, slba);

    assert(zone_idx < n->num_zones);
    return &n->zone_array[zone_idx];
}

static void zns_advance_write_pointer(struct zns_ssd *zns)
{
    struct write_pointer *wpp = &zns->wp;
    check_addr(wpp->pl, zns->num_plane);
    wpp->pl++;
    if (wpp->pl == zns->num_plane) {
        wpp->pl = 0;
        check_addr(wpp->lun, zns->num_lun);
        wpp->lun++;
        if (wpp->lun == zns->num_lun) {
            wpp->lun = 0;
            check_addr(wpp->ch, zns->num_ch);
            wpp->ch++;
            /* in this case, we should go to next lun */
            if (wpp->ch == zns->num_ch) {
                wpp->ch= 0;
            }
        }
    }
}

static uint64_t zns_advance_status(struct zns_ssd *zns, struct ppa *ppa,struct nand_cmd *ncmd)
{
    int c = ncmd->cmd;

    uint64_t nand_stime;
    uint64_t req_stime = (ncmd->stime == 0) ? \
        qemu_clock_get_ns(QEMU_CLOCK_REALTIME) : ncmd->stime;

    //plane level parallism
    struct zns_plane *pl = get_plane(zns, ppa);

    uint64_t lat = 0;
    int nand_type = get_blk(zns,ppa)->nand_type;

    uint64_t read_delay = zns->timing.pg_rd_lat[nand_type];
    uint64_t write_delay = zns->timing.pg_wr_lat[nand_type];
    uint64_t erase_delay = zns->timing.blk_er_lat[nand_type];

    switch (c) {
    case NAND_READ:
        nand_stime = (pl->next_plane_avail_time < req_stime) ? req_stime : \
                     pl->next_plane_avail_time;
        pl->next_plane_avail_time = nand_stime + read_delay;
        lat = pl->next_plane_avail_time - req_stime;
	    break;

    case NAND_WRITE:
	    nand_stime = (pl->next_plane_avail_time < req_stime) ? req_stime : \
		            pl->next_plane_avail_time;
	    pl->next_plane_avail_time = nand_stime + write_delay;
	    lat = pl->next_plane_avail_time - req_stime;
	    break;

    case NAND_ERASE:
        nand_stime = (pl->next_plane_avail_time < req_stime) ? req_stime : \
                        pl->next_plane_avail_time;
        pl->next_plane_avail_time = nand_stime + erase_delay;
        lat = pl->next_plane_avail_time - req_stime;
        break;

    default:
        /* To silent warnings */
        ;
    }

    return lat;
}

static inline bool valid_ppa(struct zns_ssd *zns, struct ppa *ppa)
{
    int ch = ppa->g.ch;
    int lun = ppa->g.fc;
    int pl = ppa->g.pl;
    int blk = ppa->g.blk;
    int pg = ppa->g.pg;
    int sub_pg = ppa->g.spg;

    if (ch >= 0 && ch < zns->num_ch && lun >= 0 && lun < zns->num_lun && pl >=
        0 && pl < zns->num_plane && blk >= 0 && blk < zns->num_blk && pg>=0 && pg < zns->num_page && sub_pg >= 0 && sub_pg < ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE)
        return true;

    return false;
}

static inline bool mapped_ppa(struct ppa *ppa)
{
    return !(ppa->ppa == UNMAPPED_PPA);
}

static struct ppa get_new_page(struct zns_ssd *zns)
{
    struct write_pointer *wpp = &zns->wp;
    struct ppa ppa;
    ppa.ppa = 0;
    ppa.g.ch = wpp->ch;
    ppa.g.fc = wpp->lun;
    ppa.g.pl = wpp->pl;
    ppa.g.blk = zns->active_zone;
    ppa.g.V = 1; //not padding page
    if(!valid_ppa(zns,&ppa))
    {
        ftl_err("[Misao] invalid ppa: ch %u lun %u pl %u blk %lu pg %u subpg  %u \n",ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg);
        ppa.ppa = UNMAPPED_PPA;
    }
    return ppa;
}

static int zns_get_wcidx(struct zns_ssd* zns)
{
    int i;
    for(i = 0;i < zns->cache.num_wc;i++)
    {
        if(zns->cache.write_cache[i].sblk==zns->active_zone)
        {
            return i;
        }
    }
    return -1;
}

static uint64_t zns_read(struct zns_ssd *zns, NvmeRequest *req)
{
    uint64_t lba = req->slba;
    uint32_t nlb = req->nlb;
    uint64_t secs_per_pg = LOGICAL_PAGE_SIZE/zns->lbasz;
    uint64_t start_lpn = lba / secs_per_pg;
    uint64_t end_lpn = (lba + nlb - 1) / secs_per_pg;
    //int wcidx = zns_get_wcidx(zns);
    struct ppa ppa;
    uint64_t lpn;
    uint64_t sublat, maxlat = 0;
    
    /* normal IO read path */
    for (lpn = start_lpn; lpn <= end_lpn; lpn++) {
        ppa = get_maptbl_ent(zns, lpn);
        if (!mapped_ppa(&ppa) || !valid_ppa(zns, &ppa)) {
            continue;
        }

        struct nand_cmd srd;
        srd.type = USER_IO;
        srd.cmd = NAND_READ;
        srd.stime = req->stime;

        sublat = zns_advance_status(zns, &ppa, &srd);
        // femu_log("[R] lpn:\t%lu\t<--ch:\t%u\tlun:\t%u\tpl:\t%u\tblk:\t%lu\tpg:\t%u\tsubpg:\t%u\tlat\t%lu\n",lpn,ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg,sublat);
        maxlat = (sublat > maxlat) ? sublat : maxlat;
    }

    return maxlat;
}

static uint64_t zns_wc_flush_reordering(struct zns_ssd* zns, int wcidx, int type,uint64_t stime, NvmeRequest *req, uint32_t size[4])
{
    int i,j,subpage;
    struct ppa ppa;
    struct ppa oldppa;
    uint64_t lpn;
    int flash_type = zns->flash_type;
    uint64_t sublat = 0, maxlat = 0;
    //uint64_t cache_used = zns->cache.write_cache[wcidx].used;
    i = 0;
    int ii=0;
    int a = 0, b = 0;
    //int comp_cnt=0;
    int jj;
    //pthread_spin_lock(&zns->lock);
    while(i < zns->cache.write_cache[wcidx].used)
    {
        /* new write */
        ppa = get_new_page(zns);
        //femu_log("new page: %d\n",ppa.g.pg);
        ppa.g.comp_scheme=req->is_compress;
        for(j = 0; j < flash_type ;j++)
        {
            ppa.g.pg = get_blk(zns,&ppa)->page_wp;
            // femu_log("page_wp: %d\n",ppa.g.pg);
            if (j%2==1) {
                get_blk(zns,&ppa)->page_wp++;
                jj=2;
            }
            if (j == 0 ) {
                ii=zns->cache.write_cache[wcidx].max_size_idx*32;
            }
            else if (j == 1) {
                ii = zns->cache.write_cache[wcidx].min_size_idx*32;
            }
            else {
                
                    // 가능한 6가지 조합을 모두 분기
                if ((zns->cache.write_cache[wcidx].min_size_idx == 0 && zns->cache.write_cache[wcidx].max_size_idx == 1) || (zns->cache.write_cache[wcidx].min_size_idx == 1 && zns->cache.write_cache[wcidx].max_size_idx == 0))      { a = 2; b = 3; }
                else if ((zns->cache.write_cache[wcidx].min_size_idx == 0 && zns->cache.write_cache[wcidx].max_size_idx == 2) || (zns->cache.write_cache[wcidx].min_size_idx == 2 && zns->cache.write_cache[wcidx].max_size_idx == 0)) { a = 1; b = 3; }
                else if ((zns->cache.write_cache[wcidx].min_size_idx == 0 && zns->cache.write_cache[wcidx].max_size_idx == 3) || (zns->cache.write_cache[wcidx].min_size_idx == 3 && zns->cache.write_cache[wcidx].max_size_idx == 0)) { a = 1; b = 2; }
                else if ((zns->cache.write_cache[wcidx].min_size_idx == 1 && zns->cache.write_cache[wcidx].max_size_idx == 2) || (zns->cache.write_cache[wcidx].min_size_idx == 2 && zns->cache.write_cache[wcidx].max_size_idx == 1)) { a = 0; b = 3; }
                else if ((zns->cache.write_cache[wcidx].min_size_idx == 1 && zns->cache.write_cache[wcidx].max_size_idx == 3) || (zns->cache.write_cache[wcidx].min_size_idx == 3 && zns->cache.write_cache[wcidx].max_size_idx == 1)) { a = 0; b = 2; }
                else if ((zns->cache.write_cache[wcidx].min_size_idx == 2 && zns->cache.write_cache[wcidx].max_size_idx == 3) || (zns->cache.write_cache[wcidx].min_size_idx == 3 && zns->cache.write_cache[wcidx].max_size_idx == 2)) { a = 0; b = 1; }
                ii = (j == 2 ? a : b) * 32;
            }
            // femu_log("j=%d\tii=%d\n",j,ii);
            for(subpage = 0;subpage < ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE;subpage++)
            {
                if(i+subpage >= zns->cache.write_cache[wcidx].used)
                {
                    //No need to write an invalid page
                    break;
                }
                lpn = zns->cache.write_cache[wcidx].lpns[ii+8*subpage];
                //femu_log("lpl updated:%lu subpage:%d i:%d\n",lpn,subpage,i);
                oldppa = get_maptbl_ent(zns, lpn);
                if (mapped_ppa(&oldppa)) {
                    /* FIXME: Misao: update old page information*/
                }
                ppa.g.spg = jj + subpage/2;
                /* update maptbl */
                set_maptbl_ent(zns, lpn, &ppa);
                // femu_log("[F] lpn:\t%lu\t-->ch:\t%u\tlun:\t%u\tpl:\t%u\tblk:\t%lu\tpg:\t%u\tsubpg:\t%u\tlat\t%lu\tis_comp\t%u\tcomp_mapped:%u\n",lpn,ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg,sublat,req->is_compress,ppa.g.comp_scheme);
            }
            jj=0;
            i+=(ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE)*8;
        }
        //FIXME Misao: identify padding page
        if(ppa.g.V)
        {
            struct nand_cmd swr;
            swr.type = type;
            swr.cmd = NAND_WRITE;
            swr.stime = stime;
            /* get latency statistics */
            // sublat += TLC_PROGRAM_LATENCY_NS;
            sublat = zns_advance_status(zns, &ppa, &swr);
            maxlat = (sublat > maxlat) ? sublat : maxlat;
        }
        // femu_log("i:%d\n",i);
        

        zns_advance_write_pointer(zns);
    }
    //pthread_spin_lock(&zns->lock);
    zns->cache.write_cache[wcidx].used = 0;
    zns->cache.write_cache[wcidx].avg_comp_size = 0;
    zns->cache.write_cache[wcidx].min_comp_size = 0;
    zns->cache.write_cache[wcidx].max_comp_size = 0;

    return maxlat;
}



static uint64_t zns_wc_flush_compaction(struct zns_ssd* zns, int wcidx, int type,uint64_t stime, NvmeRequest *req)
{
    int i,j,subpage;
    struct ppa ppa;
    struct ppa oldppa;
    uint64_t lpn;
    int flash_type = zns->flash_type;
    uint64_t sublat = 0, maxlat = 0;
    //uint64_t cache_used = zns->cache.write_cache[wcidx].used;
    i = 0;
    //int comp_cnt=0;
    int jj;
    //pthread_spin_lock(&zns->lock);
    while(i < zns->cache.write_cache[wcidx].used)
    {
        /* new write */
        ppa = get_new_page(zns);
        //femu_log("new page: %d\n",ppa.g.pg);
        ppa.g.comp_scheme=req->is_compress;
        for(j = 0; j < flash_type ;j++)
        {
            ppa.g.pg = get_blk(zns,&ppa)->page_wp;
            // femu_log("page_wp: %d\n",ppa.g.pg);
            if (j%2==1) {
                get_blk(zns,&ppa)->page_wp++;
                jj=2;
            }
            
            for(subpage = 0;subpage < ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE;subpage++)
            {
                if(i+subpage >= zns->cache.write_cache[wcidx].used)
                {
                    //No need to write an invalid page
                    break;
                }
                lpn = zns->cache.write_cache[wcidx].lpns[i+8*subpage];
                //femu_log("lpl updated:%lu subpage:%d i:%d\n",lpn,subpage,i);
                oldppa = get_maptbl_ent(zns, lpn);
                if (mapped_ppa(&oldppa)) {
                    /* FIXME: Misao: update old page information*/
                }
                ppa.g.spg = jj + subpage/2;
                /* update maptbl */
                set_maptbl_ent(zns, lpn, &ppa);
                // femu_log("[F] lpn:\t%lu\t-->ch:\t%u\tlun:\t%u\tpl:\t%u\tblk:\t%lu\tpg:\t%u\tsubpg:\t%u\tlat\t%lu\tis_comp\t%u\tcomp_mapped:%u\n",lpn,ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg,sublat,req->is_compress,ppa.g.comp_scheme);
            }
            jj=0;
            i+=(ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE)*8;
        }
        //FIXME Misao: identify padding page
        if(ppa.g.V)
        {
            struct nand_cmd swr;
            swr.type = type;
            swr.cmd = NAND_WRITE;
            swr.stime = stime;
            /* get latency statistics */
            // sublat += TLC_PROGRAM_LATENCY_NS;
            sublat = zns_advance_status(zns, &ppa, &swr);
            maxlat = (sublat > maxlat) ? sublat : maxlat;
        }
        // femu_log("i:%d\n",i);
        

        zns_advance_write_pointer(zns);
    }
    //pthread_spin_lock(&zns->lock);
    zns->cache.write_cache[wcidx].used = 0;
    zns->cache.write_cache[wcidx].avg_comp_size = 0;
    zns->cache.write_cache[wcidx].min_comp_size = 0;
    zns->cache.write_cache[wcidx].max_comp_size = 0;

    return maxlat;
}


static uint64_t zns_wc_flush(struct zns_ssd* zns, int wcidx, int type,uint64_t stime, NvmeRequest *req, uint32_t size[4])
{
    int i,j,subpage;
    struct ppa ppa;
    struct ppa oldppa;
    uint64_t lpn;
    int flash_type = zns->flash_type;
    uint64_t sublat = 0, maxlat = 0;
    //uint64_t cache_used = zns->cache.write_cache[wcidx].used;
    i = 0;
    //int comp_cnt=0;
    //pthread_spin_lock(&zns->lock);
    femu_log("[NORMAL FLUSH INIT]\n");
    // femu_log("[FLUSH] size[0]:%u\t,size[1]:%u\t,size[2]:%u\t,size[3]:%u\n",size[0],size[1],size[2],size[3]);
    while(i < zns->cache.write_cache[wcidx].used)
    {
        /* new write */
        ppa = get_new_page(zns);
        //femu_log("new page: %d\n",ppa.g.pg);
        ppa.g.comp_scheme=req->is_compress;
        for(j = 0; j < flash_type ;j++)
        {
            ppa.g.pg = get_blk(zns,&ppa)->page_wp;
            // femu_log("page_wp: %d\n",ppa.g.pg);
            get_blk(zns,&ppa)->page_wp++;
            
            if(size[j]<=16){
                ppa.g.comp_scheme=ONLY_COMPRESS;
            }
            
            for(subpage = 0;subpage < ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE;subpage++)
            {
                if(i+subpage >= zns->cache.write_cache[wcidx].used)
                {
                    //No need to write an invalid page
                    break;
                }
                lpn = zns->cache.write_cache[wcidx].lpns[i+8*subpage];
                //femu_log("lpl updated:%lu subpage:%d i:%d\n",lpn,subpage,i);
                oldppa = get_maptbl_ent(zns, lpn);
                if (mapped_ppa(&oldppa)) {
                    /* FIXME: Misao: update old page information*/
                }
                if (ppa.g.comp_scheme == ONLY_COMPRESS) {
                    ppa.g.spg = subpage/2;
                }
                else {
                    ppa.g.spg = subpage;
                }
                /* update maptbl */
                set_maptbl_ent(zns, lpn, &ppa);
                // femu_log("[F] lpn:\t%lu\t-->ch:\t%u\tlun:\t%u\tpl:\t%u\tblk:\t%lu\tpg:\t%u\tsubpg:\t%u\tlat\t%lu\tis_comp\t%u\tcomp_mapped:%u\n",lpn,ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg,sublat,req->is_compress,ppa.g.comp_scheme);
            }
            ppa.g.comp_scheme = NON_COMPRESS;
            i+=(ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE)*8;
        }
        //FIXME Misao: identify padding page
        if(ppa.g.V)
        {
            struct nand_cmd swr;
            swr.type = type;
            swr.cmd = NAND_WRITE;
            swr.stime = stime;
            /* get latency statistics */
            // sublat += TLC_PROGRAM_LATENCY_NS;
            sublat = zns_advance_status(zns, &ppa, &swr);
            maxlat = (sublat > maxlat) ? sublat : maxlat;
        }
        // femu_log("i:%d\n",i);
        
        
        zns_advance_write_pointer(zns);
    }
    //pthread_spin_lock(&zns->lock);
    zns->cache.write_cache[wcidx].used = 0;
    zns->cache.write_cache[wcidx].avg_comp_size = 0;
    zns->cache.write_cache[wcidx].min_comp_size = 0;
    zns->cache.write_cache[wcidx].max_comp_size = 0;

    return maxlat;
}

// static uint32_t get_random_size_ver1(void){
//     static int seeded = 0;
//     int list_num = 17;
//     if (!seeded) {
//         srand((unsigned int)time(NULL));
//         seeded = 1;
//     }    
//     uint32_t options[] = {28, 24, 16, 12,10,9,8,8,8,8,7,7,6,4,3,2,1};
//     uint32_t size = options[rand()%list_num];

//     return size;
// }

static uint32_t get_random_size(void) {
    static int initialized = 0;
    //nci_highCR&Dense
    // static uint32_t options[] = {3, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4, 3, 4, 4, 3, 3, 3, 3, 4, 4, 4, 3, 4, 4, 4, 3, 5, 4, 4, 4, 3, 4, 4, 4, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 5, 4, 4, 3, 3, 4, 5, 5, 5, 5, 5, 4, 4, 4, 4, 3, 4, 4, 3, 3, 4, 4, 5, 5, 4, 4, 4, 4, 5, 5, 5, 4, 3, 4, 4, 5, 4, 4, 5, 4, 5, 4, 3, 4, 4, 2, 4, 3, 4, 5, 4, 3, 4, 4, 3, 3, 4, 3, 5, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 5, 4, 4, 3, 2, 5, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 3, 3, 4, 4, 3, 4, 4, 3, 4, 4, 3, 4, 4, 4, 4, 3, 3, 3, 4, 4, 4, 4, 3, 3, 3, 4, 3, 3, 3, 4, 4, 4, 3, 3, 3, 4, 4, 4, 4, 4, 4, 3, 3, 4, 3, 3, 3, 3, 4, 4, 4, 4, 4, 5, 3, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 5, 4, 4, 4, 4, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 5, 4, 3, 4, 3, 3, 4, 3, 3, 4, 3, 3, 4, 3, 4, 5, 4, 5, 4, 4, 5, 4, 4, 4, 4, 4, 4, 3, 4, 4, 5, 4, 3, 4, 5, 5, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 5, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 5, 5, 4, 3, 4, 4, 4, 5, 4, 4, 4, 4, 4, 3, 3, 4, 5, 4, 4, 4, 3, 3, 3, 4, 4, 4, 4, 4, 3, 4, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 2, 3, 4, 2, 3, 3, 2, 2, 3, 3, 2, 3, 2, 3, 2, 3, 2, 4, 3, 2, 3, 3, 3, 3, 4, 2, 3, 3, 3, 2, 2, 2, 3, 2, 3, 4, 3, 3, 3, 3, 3, 3, 4, 3, 2, 3, 4, 3, 3, 2, 3, 3, 2, 3, 3, 2, 2, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 2, 4, 3, 4, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 3, 4, 3, 3, 3, 3, 5, 5, 5, 5, 5, 5, 5, 5, 3, 5, 5, 5, 4, 4, 4, 3, 3, 4, 4, 3, 5, 4, 4, 3, 3, 4, 3, 4, 3, 3, 4, 4, 4, 3, 3, 3, 4, 4, 3, 4, 3, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 5, 3, 4, 3, 4, 4, 4, 3, 4, 4, 5, 4, 4, 5, 5, 4, 4, 5, 3, 5, 5, 5, 5, 1, 5, 5, 5, 5, 4, 3, 4, 5, 4, 5, 4, 4, 4, 4, 4, 5, 4, 4, 5, 5, 4, 3, 4, 3, 3, 3, 3, 3, 4, 3, 4, 4, 4, 4, 3, 3, 4, 3, 3, 4, 3, 3, 3, 4, 3, 3, 3, 4, 3, 2, 3, 3, 4, 3, 4, 3, 3, 4, 4, 5, 4, 3, 4, 4, 3, 3, 4, 3, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 3, 5, 3, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 3, 4, 3, 3, 4, 3, 4, 4, 3, 3, 3, 4, 4, 5, 3, 4, 4, 4, 5, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 3, 3, 4, 5, 3, 4, 4, 4, 4, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 4, 4, 5, 4, 4, 3, 4, 4, 5, 3, 4, 5, 5, 4, 3, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 3, 4, 3, 3, 3, 3, 3, 4, 3, 5, 5, 3, 3, 4, 4, 4, 3, 4, 3, 3, 5, 4, 3, 5, 5, 5, 4, 5, 4, 5, 4, 5, 4, 4, 3, 4, 4, 3, 4, 3, 4, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 4, 4, 3, 3, 4, 3, 4, 4, 3, 4, 4, 3, 3, 4, 3, 5, 5, 3, 4, 4, 4, 4, 4, 3, 4, 3, 3, 4, 3, 3, 4, 4, 4, 3, 4, 4, 4, 3, 3, 3, 4, 4, 3, 5, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 3, 4, 3, 4, 4, 3, 3, 4, 4, 5, 3, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 5, 5, 5, 4, 4, 5, 3, 4, 5, 4, 4, 4, 5, 4, 4, 3, 4, 4, 4, 3, 4, 4, 4, 4, 4, 5, 5, 5, 4, 4, 3, 3, 4, 5, 3, 3, 3, 4, 4, 3, 4, 4, 3, 3, 3, 4, 4, 4, 3, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 4, 4, 4, 5, 5, 4, 4, 4, 4, 4, 4, 3, 3, 4, 4, 3, 4, 4, 4, 3, 4, 3, 3, 4, 4, 4, 3, 3, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 3, 5, 3, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 3, 4, 4, 3, 4, 4, 5, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 4, 3, 5, 5, 4, 4, 5, 4, 4, 4, 4, 4, 4, 5, 5, 5, 5, 4, 4, 3, 4, 5, 4, 4, 4, 5, 4, 5, 5, 5, 5, 4, 4, 4, 4, 5, 5, 4, 5, 5, 4, 4, 4, 5, 5, 4, 5, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 3, 4, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 5, 3, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 3, 4, 4, 5, 4, 4, 4, 5, 4, 5, 5, 4, 5, 5, 4, 5, 4, 4, 4, 4, 5, 4, 5, 5, 4, 5, 5, 5, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 5, 5, 4, 4, 4, 4, 4, 5, 4, 3, 4, 4, 4, 4, 4, 3, 3, 3, 4, 4, 5, 3, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 5, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 3, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 3, 4, 3, 3, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 3, 4, 3, 4, 4, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 5, 4, 4, 3, 3, 4, 4, 4, 4, 3, 4, 5, 4, 4, 4, 5, 5, 4, 4, 5, 5, 4, 4, 4, 4, 3, 4, 3, 3, 4, 4, 5, 4, 3, 5, 5, 4, 4, 4, 4, 4, 4, 4, 5, 3, 5, 3, 4, 5, 4, 4, 4, 4, 5, 5, 4, 4, 5, 4, 3, 4, 4, 5, 5, 4, 3, 5, 3, 4, 4, 5, 4, 4, 4, 4, 4, 4, 3, 3, 3, 3, 3, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4, 4, 3, 4, 4, 5, 3, 3, 4, 3, 3, 4, 4, 4, 4, 4, 4, 3, 3, 4, 4, 3, 3, 3, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 3, 4, 4, 3, 4, 3, 4, 3, 2, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 5, 4, 4, 3, 3, 2, 3, 2, 3, 3, 2, 2, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 3, 3, 4, 3, 3, 3, 4, 4, 3, 3, 4, 4, 4, 4, 4, 5, 4, 5, 4, 4, 4, 4, 4, 3, 4, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 5, 3, 3, 3, 3, 4, 4, 4, 4, 3, 4, 4, 4, 3, 4, 3, 4, 4, 4, 4, 4, 4, 5, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 3, 3, 4, 3, 4, 3, 4, 3, 3, 3, 3, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 3, 4, 4, 3, 3, 4, 4, 4, 5, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 3, 4, 4, 4, 3, 4, 4, 5, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 5, 4, 5, 3, 3, 4, 4, 3, 3, 4, 4, 4, 4, 3, 4, 3, 3, 3, 3, 5, 4, 4, 4, 5, 4, 5, 4, 3, 3, 3, 4, 4, 3, 3, 4, 5, 5, 4, 4, 3, 4, 4, 4, 4, 4, 3, 4, 4, 4, 2, 3, 4, 4, 4, 4, 3, 3, 3, 4, 4, 4, 5, 4, 4, 4, 3, 4, 5, 4, 4, 5, 4, 4, 4, 3, 4, 4, 4, 3, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 3, 4, 3, 3, 4, 5, 3, 4, 4, 4, 4, 5, 5, 5, 5, 5, 4, 4, 4, 4, 5, 3, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 4, 4, 4, 4, 5, 5, 3, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 4, 4, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 4, 3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 3, 3, 4, 3, 4, 4, 4, 2, 3, 3, 3, 4, 3, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 3, 3, 4, 3, 4, 4, 3, 3, 4, 4, 3, 3, 3, 4, 4, 4, 4, 3, 3, 4, 4, 4, 4, 4};

    //xml_highCR&Sparse
    // static uint32_t options[] = {4, 3, 5, 5, 4, 4, 5, 5, 5, 5, 5, 5, 3, 5, 5, 5, 5, 5, 5, 5, 5, 4, 4, 3, 5, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 3, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 2, 4, 4, 4, 4, 4, 4, 4, 5, 4, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 3, 3, 3, 3, 3, 4, 4, 4, 3, 4, 3, 2, 4, 3, 3, 3, 3, 3, 4, 3, 4, 3, 3, 4, 3, 3, 4, 4, 3, 3, 4, 3, 2, 4, 3, 2, 2, 3, 2, 3, 4, 3, 4, 4, 4, 2, 4, 4, 2, 3, 3, 4, 3, 3, 3, 4, 2, 4, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 3, 3, 2, 2, 3, 2, 2, 3, 3, 3, 3, 3, 3, 2, 2, 2, 10, 2, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 4, 6, 6, 6, 6, 6, 12, 12, 9, 11, 9, 2, 9, 10, 9, 9, 9, 10, 10, 11, 9, 11, 2, 11, 10, 10, 9, 11, 9, 9, 9, 11, 10, 2, 10, 11, 12, 13, 11, 10, 10, 10, 10, 10, 4, 2, 10, 10, 10, 11, 11, 11, 8, 8, 9, 8, 4, 9, 9, 10, 10, 10, 9, 9, 9, 9, 10, 2, 10, 10, 10, 9, 10, 9, 8, 1, 4, 3, 3, 3, 8, 10, 11, 4, 11, 11, 10, 10, 10, 11, 11, 11, 10, 11, 4, 11, 11, 11, 12, 10, 10, 10, 10, 10, 11, 4, 11, 11, 12, 11, 10, 11, 10, 11, 12, 11, 4, 10, 11, 11, 11, 11, 10, 11, 10, 10, 5, 3, 5, 5, 5, 4, 4, 5, 5, 5, 5, 4, 3, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5};

    //webster-midCR&Dense
    // static uint32_t options[] = {15, 11, 12, 11, 11, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 11, 12, 11, 11, 12, 12, 12, 12, 12, 11, 12, 11, 11, 11, 12, 12, 12, 12, 11, 12, 11, 11, 11, 11, 12, 12, 10, 11, 11, 11, 11, 12, 10, 11, 11, 14, 14, 11, 11, 11, 12, 11, 12, 11, 11, 11, 11, 12, 10, 11, 10, 11, 10, 11, 11, 11, 11, 11, 11, 10, 11, 11, 11, 11, 11, 10, 12, 11, 11, 11, 10, 11, 10, 10, 10, 10, 11, 12, 11, 11, 11, 11, 12, 12, 11, 10, 11, 12, 12, 11, 12, 11, 11, 9, 11, 11, 12, 11, 11, 10, 11, 11, 11, 10, 11, 11, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 10, 11, 11, 10, 10, 11, 10, 10, 10, 11, 10, 11, 11, 12, 11, 11, 11, 11, 11, 10, 11, 12, 12, 12, 11, 10, 9, 12, 11, 11, 11, 12, 12, 13, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 12, 13, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 13, 11, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 12, 12, 12, 12, 12, 11, 13, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 13, 12, 12, 11, 12, 12, 11, 12, 12, 12, 11, 12, 14, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 11, 11, 12, 11, 11, 11, 12, 11, 11, 11, 11, 13, 12, 10, 11, 12, 11, 11, 12, 11, 11, 11, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 11, 12, 10, 10, 10, 9, 10, 11, 11, 12, 12, 11, 12, 11, 12, 12, 12, 11, 12, 12, 10, 10, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 11, 10, 11, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 12, 11, 12, 12, 11, 11, 11, 11, 12, 11, 11, 12, 11, 11, 11, 12, 10, 12, 12, 12, 11, 11, 12, 11, 12, 12, 13, 12, 11, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 12, 11, 12, 12, 11, 12, 12, 11, 11, 12, 12, 12, 11, 12, 11, 11, 12, 11, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 11, 11, 11, 10, 12, 11, 12, 11, 10, 11, 10, 11, 11, 9, 10, 9, 11, 10, 10, 10, 12, 10, 11, 14, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 11, 12, 12, 11, 12, 12, 11, 12, 12, 12, 11, 12, 11, 12, 12, 11, 11, 12, 12, 12, 12, 11, 12, 11, 12, 11, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 11, 12, 10, 12, 12, 11, 11, 12, 11, 10, 11, 11, 11, 11, 12, 11, 10, 11, 12, 12, 12, 12, 11, 11, 11, 11, 11, 11, 10, 12, 11, 11, 11, 11, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 11, 11, 12, 12, 11, 11, 12, 11, 11, 11, 11, 11, 12, 12, 12, 11, 11, 11, 12, 11, 12, 12, 12, 12, 12, 11, 11, 11, 10, 10, 11, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 10, 10, 12, 10, 11, 10, 10, 10, 11, 12, 11, 12, 11, 12, 11, 11, 12, 12, 12, 11, 11, 12, 11, 12, 13, 12, 11, 11, 11, 11, 11, 11, 11, 12, 11, 12, 12, 12, 11, 11, 11, 11, 11, 11, 11, 12, 12, 11, 12, 12, 11, 11, 11, 11, 12, 12, 11, 12, 12, 11, 11, 12, 12, 11, 12, 12, 11, 12, 11, 11, 10, 10, 12, 11, 11, 12, 12, 12, 12, 12, 12, 11, 12, 11, 12, 11, 12, 12, 14, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 12, 11, 11, 11, 11, 12, 11, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11, 12, 12, 12, 12, 11, 11, 11, 12, 12, 12, 11, 11, 12, 11, 12, 11, 11, 11, 11, 11, 12, 11, 12, 11, 11, 11, 11, 12, 12, 11, 11, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 11, 11, 12, 12, 12, 12, 12, 12, 13, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 15, 12, 11, 11, 12, 13, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 10, 12, 12, 12, 12, 11, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11, 12, 11, 12, 12, 12, 12, 11, 11, 12, 11, 10, 10, 10, 11, 11, 11, 12, 12, 11, 11, 12, 11, 12, 12, 12, 11, 12, 12, 11, 11, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 11, 11, 12, 11, 12, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 12, 12, 12, 11, 11, 11, 11, 11, 11, 11, 12, 12, 11, 11, 12, 12, 11, 12, 11, 12, 12, 11, 11, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 13, 11, 12, 12, 11, 11, 12, 12, 11, 11, 11, 12, 11, 10, 12, 11, 12, 12, 11, 12, 12, 11, 11, 12, 11, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 10, 12, 12, 12, 11, 11, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 11, 11, 12, 12, 11, 12, 12, 12, 12, 11, 11, 12, 12, 11, 12, 11, 10, 12, 11, 11, 11, 10, 11, 11, 11, 11, 11, 12, 11, 12, 12, 11, 12, 12, 10, 12, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 10, 11, 11, 12, 11, 11, 12, 11, 11, 11, 11, 12, 11, 12, 11, 12, 11, 12, 11, 13, 14, 12, 12, 12, 12, 12, 12, 12, 13, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 11, 12, 11, 12, 12, 12, 11, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 11, 10, 12, 12, 12, 12, 12, 12, 11, 11, 12, 11, 12, 11, 12, 12, 11, 11, 12, 11, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 11, 12, 12, 12, 11, 11, 11, 11, 10, 12, 10, 11, 12, 12, 11, 11, 12, 12, 12, 11, 12, 11, 12, 11, 12, 12, 11, 11, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 12, 13, 12, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 10, 10, 9, 9, 10, 10, 11, 10, 11, 10, 10, 11, 11, 11, 10, 10, 10, 12, 11, 12, 12, 11, 10, 10, 9, 9, 10, 9, 11, 12, 9, 10, 10, 11, 11, 11, 12, 12, 11, 13, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 11, 11, 12, 12, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 11, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 11, 12, 10, 12, 12, 12, 12, 12, 11, 11, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 13, 12, 11, 12, 11, 12, 11, 12, 12, 12, 11, 12, 11, 12, 11, 11, 12, 12, 14, 13, 12, 11, 13, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 12, 12, 10, 12, 12, 13, 13, 13, 13, 12, 13, 13, 13, 14, 13, 14, 13, 13, 13, 13, 12, 13, 13, 13, 13, 13, 13, 12, 13, 13, 14, 11, 13, 13, 13, 13, 13, 13, 13, 14, 13, 13, 12, 14, 14, 13, 14, 13, 13, 13, 13, 13, 14, 12, 13, 13, 13, 13, 13, 13, 13, 13, 13, 12, 11, 12, 13, 13, 13, 13, 13, 13, 13, 13, 14, 13, 11, 13, 13, 13, 12, 13, 13, 12, 13, 12, 12, 12, 13, 13, 12, 13, 13, 13, 13, 13, 13, 14, 12, 13, 6, 11, 12, 12, 11, 11, 11, 11, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 13, 14, 12, 12, 12, 12, 13, 13, 11, 12, 12, 12, 12, 12, 11, 12, 13, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 11, 11, 11, 11, 12, 11, 11, 12, 11, 11, 12, 12, 11, 11, 10, 11, 12, 12, 11, 11, 11, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 11, 12, 10, 12, 11, 12, 11, 11, 12, 12, 12, 11, 12, 11, 11, 11, 11, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 12, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 12, 11, 11, 11, 12, 12, 11, 11, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 13, 12, 12, 13, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 13, 14, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11, 11, 12, 11, 11, 11, 12, 11, 11, 12, 11, 11, 11, 10, 12, 11, 11, 12, 11, 10, 12, 11, 11, 11, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 12, 10, 11, 11, 11, 11, 12, 12, 11, 12, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 11, 12, 12, 12, 12, 11, 12, 12, 12, 11, 11, 10, 10, 11, 11, 11, 10, 11, 11, 11, 11, 10, 10, 11, 10, 12, 11, 11, 11, 11, 11, 11, 10, 10, 11, 10, 12, 12, 11, 11, 11, 11, 11, 11, 11, 11, 13, 12, 12, 12, 13, 12, 13, 11, 12, 12, 11, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 12, 11, 11, 12, 12, 12, 11, 11, 12, 12, 12, 12, 11, 11, 12, 10, 11, 11, 11, 12, 11, 11, 12, 11, 11, 12, 11, 12, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 12, 11, 12, 11, 11, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 11, 12, 12, 12, 11, 11, 11, 11, 12, 11, 10, 11, 11, 11, 11, 11, 11, 12, 11, 11, 11, 12, 11, 12, 10, 11, 11, 11, 11, 12, 13, 14, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 11, 11, 12, 11, 11, 11, 12, 12, 12, 12, 11, 12, 11, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 11, 12, 11, 11, 12, 11, 11, 12, 11, 11, 11, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 11, 12, 11, 11, 12, 12, 12, 11, 11, 12, 12, 11, 12, 12, 11, 12, 12, 12, 12, 11, 12, 12, 11, 12, 12, 12, 11, 12, 11, 12, 12, 11, 12, 11, 12, 12, 12, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 11, 11, 12, 11, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 11, 11, 11, 11, 12, 11, 12, 12, 12, 12, 13, 12, 12, 11, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11, 12, 12, 11, 12, 12, 12, 13, 12, 11, 12, 11, 12, 12, 12, 11, 12, 12, 12, 12, 13, 12, 12, 11, 12, 12, 12, 10, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 12, 12, 12, 12, 11, 11, 12, 12, 12, 12, 12, 12, 12, 11, 12, 12, 11, 12, 11};

    //Mozilla-midCR&Sparse
    // static uint32_t options[] = {10, 15, 32, 5, 5, 6, 7, 7, 7, 7, 7, 7, 9, 31, 7, 7, 6, 5, 5, 5, 5, 5, 5, 5, 30, 5, 5, 5, 5, 5, 5, 4, 4, 3, 4, 31, 6, 10, 10, 9, 12, 15, 11, 8, 10, 10, 32, 12, 12, 10, 11, 12, 12, 10, 8, 9, 8, 32, 8, 9, 11, 11, 11, 11, 9, 9, 11, 8, 32, 13, 15, 11, 15, 16, 18, 16, 15, 13, 12, 31, 15, 17, 16, 16, 14, 17, 11, 10, 9, 8, 31, 10, 13, 9, 8, 8, 12, 16, 11, 8, 9, 31, 7, 11, 14, 12, 14, 17, 10, 10, 9, 10, 30, 32, 8, 8, 8, 13, 9, 8, 10, 17, 15, 9, 32, 9, 11, 11, 13, 9, 12, 11, 10, 15, 9, 32, 13, 18, 17, 17, 16, 14, 15, 14, 14, 15, 31, 14, 13, 13, 8, 13, 11, 11, 12, 14, 12, 31, 15, 17, 17, 16, 17, 12, 16, 8, 14, 12, 32, 12, 13, 15, 15, 18, 12, 9, 11, 9, 14, 16, 9, 9, 5, 5, 5, 13, 15, 14, 13, 12, 9, 11, 15, 18, 16, 14, 17, 16, 15, 14, 14, 9, 16, 18, 10, 14, 15, 17, 17, 15, 13, 15, 2, 15, 15, 15, 16, 17, 15, 14, 15, 17, 14, 31, 20, 16, 16, 17, 16, 15, 15, 16, 16, 15, 16, 27, 17, 15, 15, 15, 16, 16, 16, 16, 15, 13, 32, 12, 7, 15, 16, 14, 15, 13, 14, 16, 13, 32, 15, 13, 15, 15, 17, 14, 13, 16, 18, 19, 32, 16, 16, 13, 14, 14, 14, 15, 15, 14, 15, 31, 17, 16, 15, 14, 15, 14, 16, 15, 20, 18, 31, 17, 16, 17, 16, 15, 16, 15, 14, 13, 14, 32, 16, 18, 16, 19, 16, 16, 15, 16, 11, 13, 32, 16, 11, 16, 20, 10, 10, 12, 14, 11, 8, 32, 11, 11, 12, 10, 6, 6, 6, 10, 10, 9, 30, 32, 7, 13, 14, 4, 7, 5, 5, 4, 4, 4, 32, 4, 4, 5, 4, 4, 4, 3, 5, 4, 4, 32, 4, 5, 6, 6, 6, 5, 5, 6, 5, 5, 31, 5, 5, 5, 5, 5, 5, 5, 5, 5, 4, 32, 5, 5, 4, 6, 3, 3, 6, 9, 9, 7, 8, 7, 6, 5, 8, 4, 5, 4, 4, 4, 4, 1, 4, 4, 4, 5, 5, 5, 8, 7, 7, 7, 19, 8, 7, 7, 7, 7, 7, 8, 7, 8, 7, 27, 7, 7, 7, 6, 16, 16, 18, 19, 11, 7, 12, 7, 6, 6, 6, 6, 6, 6, 6, 8, 7, 29, 30, 5, 6, 6, 7, 7, 8, 7, 7, 7, 9, 31, 7, 7, 7, 5, 5, 5, 5, 5, 5, 5, 27, 5, 4, 3, 4, 6, 7, 7, 7, 11, 11, 27, 9, 12, 11, 11, 13, 12, 11, 11, 10, 11, 30, 8, 19, 22, 20, 20, 18, 17, 17, 18, 17, 32, 17, 15, 18, 20, 17, 19, 16, 15, 17, 21, 30, 18, 17, 16, 14, 14, 16, 15, 16, 18, 15, 27, 16, 16, 19, 18, 20, 19, 22, 17, 16, 17, 28, 19, 16, 18, 18, 16, 17, 17, 11, 12, 17, 26, 16, 15, 16, 17, 15, 16, 13, 15, 17, 18, 28, 28, 18, 17, 18, 18, 17, 19, 20, 20, 19, 19, 20, 18, 19, 17, 17, 19, 19, 20, 20, 18, 19, 27, 20, 15, 14, 14, 15, 13, 15, 17, 19, 17, 28, 15, 17, 14, 17, 15, 17, 16, 17, 17, 15, 27, 15, 14, 14, 15, 16, 15, 17, 15, 16, 17, 13, 16, 16, 15, 19, 20, 10, 13, 16, 10, 16, 8, 20, 16, 17, 19, 19, 13, 16, 15, 15, 15, 6, 14, 13, 17, 18, 20, 16, 19, 15, 16, 16, 29, 14, 18, 16, 13, 18, 13, 11, 13, 12, 12, 32, 13, 6, 4, 5, 5, 5, 6, 6, 6, 5, 28, 32, 4, 4, 5, 5, 5, 6, 5, 4, 4, 5, 29, 9, 10, 10, 8, 6, 4, 3, 14, 9, 7, 31, 7, 8, 5, 6, 11, 12, 15, 14, 14, 16, 28, 16, 16, 15, 16, 12, 14, 14, 16, 16, 13, 28, 4, 7, 8, 9, 6, 14, 7, 8, 5, 12, 29, 10, 14, 15, 13, 14, 16, 17, 17, 14, 13, 32, 14, 15, 8, 5, 8, 10, 10, 10, 10, 10, 32, 4, 13, 7, 7, 8, 7, 12, 11, 12, 16, 32, 15, 14, 14, 16, 17, 16, 15, 15, 14, 6, 31, 8, 4, 12, 7, 7, 11, 14, 14, 13, 13, 30, 31, 13, 7, 6, 11, 5, 5, 7, 8, 18, 7, 31, 6, 7, 7, 8, 7, 5, 4, 10, 11, 11, 26, 10, 10, 16, 12, 16, 15, 16, 14, 13, 16, 24, 14, 16, 14, 15, 16, 14, 15, 13, 15, 15, 27, 13, 16, 15, 15, 15, 14, 14, 15, 15, 15, 31, 15, 15, 15, 12, 13, 15, 14, 14, 16, 15, 30, 15, 16, 15, 13, 14, 15, 15, 14, 16, 15, 25, 12, 14, 15, 14, 16, 15, 14, 16, 9, 13, 23, 13, 15, 15, 14, 14, 11, 9, 6, 5, 6, 19, 10, 5, 4, 13, 5, 7, 7, 10, 10, 15, 28, 32, 14, 14, 13, 10, 15, 12, 13, 13, 9, 12, 32, 14, 10, 5, 7, 11, 13, 7, 9, 9, 14, 32, 12, 15, 15, 15, 5, 9, 11, 11, 13, 15, 31, 17, 15, 15, 16, 7, 10, 9, 13, 11, 9, 32, 11, 14, 5, 8, 4, 5, 5, 5, 15, 5, 31, 6, 7, 5, 5, 10, 12, 9, 13, 16, 15, 28, 14, 14, 12, 13, 13, 13, 13, 5, 4, 4, 32, 7, 8, 11, 9, 11, 13, 15, 14, 12, 9, 28, 6, 6, 13, 7, 10, 6, 12, 11, 14, 15, 8, 15, 15, 16, 13, 15, 16, 15, 12, 3, 6, 28, 8, 10, 11, 12, 13, 8, 11, 13, 9, 7, 9, 11, 11, 14, 8, 11, 11, 16, 3, 11, 11, 13, 9, 11, 7, 11, 8, 12, 9, 14, 8, 6, 4, 6, 5, 4, 13, 10, 6, 7, 7, 8, 6, 5, 12, 11, 11, 12, 9, 14, 12, 18, 18, 15, 16, 17, 16, 13, 16, 15, 16, 15, 15, 17, 15, 18, 32, 15, 15, 15, 15, 13, 16, 16, 16, 18, 16, 32, 18, 15, 16, 17, 8, 5, 5, 7, 7, 12, 32, 9, 11, 6, 5, 6, 9, 11, 8, 7, 6, 32, 12, 11, 17, 14, 16, 14, 13, 15, 16, 17, 12, 30, 32, 17, 15, 15, 18, 13, 6, 5, 8, 6, 12, 32, 9, 9, 10, 15, 16, 16, 17, 8, 7, 7, 25, 12, 8, 7, 11, 14, 16, 17, 17, 18, 17, 27, 18, 14, 5, 6, 9, 8, 8, 7, 8, 10, 24, 10, 3, 3, 4, 4, 16, 8, 5, 7, 7, 21, 7, 5, 4, 9, 10, 12, 11, 12, 11, 17, 15, 13, 14, 10, 8, 10, 9, 7, 12, 15, 16, 31, 14, 16, 9, 6, 7, 15, 16, 12, 18, 13, 31, 12, 15, 14, 13, 13, 14, 12, 13, 11, 5, 31, 5, 5, 8, 4, 11, 10, 13, 15, 13, 5, 31, 31, 5, 3, 4, 9, 17, 7, 9, 8, 8, 4, 30, 5, 7, 13, 13, 11, 16, 9, 13, 9, 10, 31, 9, 13, 14, 7, 13, 15, 12, 15, 12, 13, 31, 11, 15, 14, 15, 16, 16, 15, 17, 6, 5, 31, 6, 8, 8, 8, 10, 9, 9, 5, 12, 11, 27, 16, 15, 15, 13, 18, 20, 23, 15, 8, 7, 27, 8, 10, 11, 16, 25, 28, 24, 9, 8, 6, 17, 11, 12, 15, 7, 5, 6, 6, 13, 13, 8, 19, 9, 10, 5, 3, 9, 11, 12, 10, 16, 16, 32, 14, 14, 12, 13, 12, 12, 14, 17, 16, 15, 31, 32, 13, 17, 14, 16, 13, 14, 16, 15, 5, 5, 32, 5, 10, 10, 12, 9, 12, 14, 14, 7, 6, 32, 13, 13, 6, 4, 4, 4, 6, 6, 7, 13, 31, 17, 5, 6, 8, 7, 7, 8, 9, 5, 5, 22, 4, 5, 9, 11, 11, 13, 8, 8, 17, 15, 21, 16, 13, 16, 16, 15, 13, 15, 14, 15, 16, 31, 15, 16, 16, 14, 13, 14, 14, 14, 13, 14, 31, 15, 15, 15, 16, 17, 17, 15, 13, 15, 15, 31, 16, 17, 17, 14, 17, 15, 11, 12, 5, 5, 31, 5, 5, 5, 8, 7, 9, 5, 14, 7, 8, 32, 23, 6, 9, 12, 16, 15, 15, 13, 14, 16, 11, 29, 5, 7, 8, 4, 6, 13, 12, 7, 8, 7, 31, 6, 3, 8, 13, 10, 9, 14, 14, 17, 16, 31, 18, 17, 16, 14, 16, 14, 11, 15, 15, 14, 31, 15, 14, 16, 8, 6, 9, 8, 3, 4, 5, 32, 12, 13, 6, 9, 7, 6, 3, 8, 11, 8, 31, 10, 17, 19, 15, 14, 19, 17, 13, 14, 17, 31, 17, 17, 16, 15, 15, 16, 14, 16, 5, 7, 31, 7, 8, 11, 10, 10, 16, 15, 5, 10, 11, 31, 15, 19, 12, 6, 6, 7, 12, 10, 9, 12, 32, 32, 11, 17, 20, 18, 18, 18, 17, 19, 17, 19, 31, 20, 20, 16, 17, 17, 7, 4, 8, 11, 5, 31, 3, 5, 4, 16, 8, 7, 8, 8, 7, 5, 32, 3, 10, 12, 13, 6, 14, 13, 15, 14, 18, 32, 16, 18, 18, 17, 15, 14, 18, 15, 18, 16, 32, 16, 17, 11, 15, 17, 17, 16, 18, 16, 15, 32, 14, 14, 9, 6, 5, 5, 10, 12, 4, 3, 32, 4, 7, 18, 10, 7, 7, 7, 7, 9, 8, 32, 5, 5, 3, 7, 10, 14, 12, 6, 16, 16, 32, 13, 14, 14, 16, 16, 15, 14, 12, 17, 16, 32, 31, 17, 17, 17, 14, 18, 16, 14, 17, 18, 18, 31, 17, 15, 16, 15, 13, 16, 13, 16, 17, 14, 32, 16, 15, 14, 16, 17, 17, 15, 6, 6, 7, 32, 10, 12, 5, 4, 4, 6, 7, 6, 10, 16, 32, 7, 7, 7, 8, 6, 5, 6, 11, 10, 12, 32, 7, 16, 13, 15, 14, 13, 9, 13, 18, 17, 32, 17, 15, 13, 13, 15, 14, 17, 15, 14, 16, 31, 12, 14, 12, 14, 15, 16, 16, 16, 15, 15, 17, 15, 15, 12, 5, 5, 5, 5, 7, 8, 10, 10, 12, 8, 11, 14, 17, 14, 18, 16, 6, 7, 32, 12, 12, 12, 18, 14, 9, 9, 14, 9, 8, 12, 11, 10, 11, 16, 14, 18, 17, 15, 5, 7, 11, 11, 12, 16, 5, 13, 9, 14, 11, 8, 9, 10, 13, 9, 7, 7, 6, 6, 5, 6, 5, 4, 5, 15, 7, 3, 5, 12, 7, 10, 9, 13, 21, 16, 7, 17, 14, 14, 14, 19, 9, 5, 7, 11, 9, 4, 10, 13, 12, 15, 11, 15, 4, 10, 13, 9, 6, 9, 5, 13, 10, 16, 15, 15, 16, 14, 6, 10, 10, 8, 13, 16, 18, 19, 17, 16, 19, 17, 9, 18, 19, 17, 11, 8, 14, 22, 21, 22, 22, 32, 8, 18, 5, 11, 12, 5, 10, 8, 13, 14, 15, 13, 17, 18, 16, 16, 23, 23, 19, 19, 19, 19, 15, 20, 16, 19, 19, 18, 17, 19, 21, 19, 17, 16, 19, 20, 21, 20, 22, 18, 20, 17, 9, 9, 14, 10, 9, 10, 19, 23, 19, 11, 6, 3, 4, 14, 16, 7, 8, 8, 6, 5, 10, 13, 13, 14, 7, 14, 13, 12, 15, 19, 12, 14, 15, 14, 17, 7, 15, 14, 17, 10, 5, 6, 7, 8, 7, 11, 11, 12, 16, 19, 18, 22, 20, 20, 20, 16, 17, 9, 16, 12, 8, 9, 8, 9, 6, 6, 8, 6, 32, 26, 9, 17, 19, 18, 15, 18, 16, 18, 16, 17, 23, 19, 18, 18, 19, 16, 17, 17, 21, 18, 20, 17, 16, 10, 15, 18, 17, 9, 8, 5, 9, 6, 16, 3, 4, 8, 5, 4, 13, 17, 12, 16, 10, 16, 14, 11, 11, 11, 16, 16, 14, 13, 3, 3, 16, 3, 5, 8, 12, 3, 13, 7, 10, 5, 9, 14, 6, 9, 6, 11, 17, 17, 17, 17, 18, 17, 15, 19, 15, 6, 6, 9, 9, 6, 9, 27, 4, 16, 4, 4, 11, 13, 17, 18, 19, 19, 19, 18, 15, 19, 18, 18, 16, 17, 17, 19, 20, 18, 17, 32, 13, 18, 16, 18, 12, 18, 19, 20, 20, 21, 19, 9, 10, 5, 8, 9, 7, 15, 21, 21, 19, 21, 8, 18, 19, 13, 7, 5, 4, 4, 4, 4, 5, 11, 6, 6, 6, 11, 16, 20, 6, 6, 6, 6, 11, 7, 6, 8, 9, 7, 6, 6, 5, 5, 4, 18, 5, 4, 4, 8, 7, 11, 10, 11, 11, 11, 8, 9, 8, 15, 15, 12, 14, 16, 16, 6, 10, 26, 12, 12, 19, 16, 15, 18, 15, 15, 15, 13, 30, 12, 14, 17, 17, 15, 14, 15, 15, 16, 15, 30, 17, 12, 11, 15, 14, 16, 16, 14, 15, 16, 7, 31, 13, 17, 17, 18, 14, 17, 16, 12, 12, 13, 16, 6, 17, 15, 13, 6, 5, 5, 5, 5, 5, 4, 4, 7, 8, 8, 10, 8, 9, 8, 9, 3, 4, 4, 5, 6, 7, 6, 8, 9, 10, 9, 3, 1, 4, 10, 16, 12, 6, 12, 7, 9, 11, 4, 12, 11, 3, 7, 6, 6, 8, 6, 6, 6, 8, 8, 5, 6, 7, 6, 7, 9, 6, 7, 7, 6, 5, 8, 6, 10, 7, 8, 6, 4, 10, 8, 6, 8, 9, 7, 7, 5, 5, 3, 5, 6, 6, 17, 25, 13, 30, 26, 26, 23, 31, 27, 22, 18, 31, 28, 32, 12, 5, 7, 14, 13, 8, 9, 8, 11, 2, 11, 7, 19, 16, 18, 18, 12, 8, 13, 9, 7, 15, 9, 16, 7, 17, 12, 10, 18, 12, 1, 8, 9, 12, 3, 4, 4, 4, 32, 5, 5, 9, 12, 9, 20, 24, 28, 31, 25, 31, 16, 17, 9, 7, 12, 16, 14, 16, 17, 19, 32, 12, 18, 31, 29, 20, 6, 11, 16, 23, 15, 32, 16, 10, 29, 29, 22, 6, 8, 12, 12, 5, 30, 7, 9, 12, 11, 6, 6, 11, 8, 9, 14, 32, 15, 16, 11, 7, 11, 9, 15, 9, 14, 15, 32, 4, 6, 10, 11, 8, 9, 16, 14, 14, 5, 32, 10, 11, 12, 18, 16, 10, 12, 3, 3, 7, 7, 32, 17, 3, 6, 7, 7, 6, 5, 4, 12, 12, 32, 8, 15, 14, 11, 13, 17, 14, 12, 14, 16, 31, 15, 18, 18, 20, 18, 14, 10, 6, 6, 9, 29, 7, 10, 11, 16, 12, 8, 12, 10, 6, 8, 31, 12, 16, 15, 11, 13, 4, 10, 14, 10, 7, 29, 11, 8, 9, 13, 13, 17, 17, 17, 13, 6, 31, 8, 3, 4, 3, 4, 4, 5, 6, 7, 7, 30, 11, 17, 12, 6, 6, 7, 6, 7, 7, 9, 30, 7, 4, 5, 5, 3, 7, 12, 10, 10, 12, 16, 11, 12, 9, 10, 14, 16, 14, 15, 16, 17, 9, 9, 15, 15, 14, 17, 17, 18, 14, 15, 13, 14, 9, 19, 16, 15, 15, 15, 18, 18, 17, 18, 15, 6, 15, 17, 15, 16, 16, 15, 17, 17, 17, 18, 3, 15, 17, 17, 17, 16, 13, 15, 15, 13, 14, 3, 15, 9, 6, 5, 5, 5, 4, 5, 5, 6, 3, 10, 5, 7, 3, 4, 12, 7, 6, 9, 13, 4, 15, 14, 14, 16, 17, 16, 14, 12, 7, 4, 4, 6, 7, 11, 7, 9, 9, 13, 16, 15, 15, 4, 17, 16, 16, 18, 6, 7, 8, 11, 9, 8, 3, 9, 9, 15, 14, 17, 8, 5, 10, 11, 11, 5, 3, 11, 15, 6, 12, 11, 7, 8, 9, 8, 9, 3, 13, 14, 12, 17, 15, 17, 9, 8, 8, 10, 3, 9, 9, 11, 15, 16, 15, 16, 13, 17, 12, 3, 10, 6, 5, 5, 12, 6, 8, 6, 7, 10, 4, 12, 14, 15, 16, 15, 16, 15, 15, 16, 16, 32, 15, 15, 9, 5, 6, 7, 3, 3, 4, 15, 32, 7, 8, 9, 5, 6, 11, 11, 11, 14, 16, 32, 16, 18, 20, 17, 14, 21, 14, 18, 16, 19, 32, 16, 17, 17, 20, 19, 14, 13, 15, 15, 15, 32, 6, 4, 5, 9, 6, 4, 12, 10, 10, 8, 5, 32, 9, 13, 15, 14, 9, 14, 16, 11, 8, 5, 32, 5, 5, 5, 5, 5, 5, 5, 4, 4, 4, 26, 5, 5, 8, 6, 10, 13, 9, 9, 4, 7, 20, 11, 9, 17, 19, 16, 17, 16, 19, 20, 15, 27, 22, 20, 17, 13, 5, 10, 6, 10, 5, 11, 32, 9, 11, 16, 16, 15, 6, 9, 7, 12, 13, 32, 16, 20, 24, 23, 23, 18, 22, 8, 9, 20, 31, 2, 13, 19, 19, 22, 22, 15, 7, 17, 8, 32, 13, 9, 5, 9, 13, 12, 17, 16, 23, 20, 32, 18, 18, 11, 12, 15, 17, 17, 17, 6, 19, 1, 32, 19, 22, 22, 11, 7, 6, 10, 11, 7, 9, 31, 5, 13, 13, 15, 14, 16, 17, 17, 18, 16, 31, 16, 13, 16, 5, 7, 6, 11, 11, 9, 11, 32, 11, 11, 12, 10, 6, 4, 3, 4, 6, 13, 32, 13, 6, 6, 6, 8, 7, 5, 4, 11, 13, 31, 13, 12, 15, 16, 16, 13, 14, 12, 13, 15, 31, 15, 17, 13, 14, 14, 12, 15, 10, 2, 5, 31, 15, 15, 13, 15, 16, 14, 14, 9, 4, 5, 32, 4, 7, 4, 9, 8, 11, 15, 15, 17, 20, 32, 17, 3, 8, 4, 4, 4, 17, 8, 10, 9, 1, 32, 5, 4, 11, 12, 10, 16, 18, 18, 15, 15, 31, 12, 16, 17, 18, 16, 15, 15, 7, 5, 10, 31, 8, 9, 6, 7, 3, 4, 3, 3, 3, 3, 31, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 31, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 32, 4, 4, 4, 4, 4, 7, 6, 7, 5, 5, 31, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 31, 7, 11, 16, 16, 16, 20, 17, 22, 6, 5, 30, 6, 5, 6, 7, 6, 5, 6, 7, 7, 7, 31, 6, 7, 6, 7, 7, 4, 6, 6, 6, 7};

    //ooffice-lowCR&Sparse
    static uint32_t options[] = {13, 20, 18, 19, 18, 21, 22, 21, 20, 21, 21, 22, 20, 21, 20, 16, 17, 16, 20, 21, 18, 21, 18, 19, 18, 13, 16, 18, 19, 17, 18, 17, 18, 16, 19, 18, 17, 18, 18, 16, 21, 21, 18, 15, 16, 21, 14, 17, 20, 20, 18, 15, 18, 19, 20, 20, 22, 20, 18, 21, 21, 20, 18, 20, 18, 19, 20, 18, 18, 18, 21, 19, 19, 18, 21, 20, 19, 20, 20, 20, 18, 18, 20, 20, 19, 22, 20, 20, 19, 19, 21, 20, 23, 20, 20, 19, 20, 17, 19, 20, 19, 20, 20, 18, 17, 18, 20, 18, 18, 21, 21, 16, 20, 19, 20, 19, 18, 19, 17, 18, 19, 20, 18, 21, 20, 20, 20, 19, 19, 19, 17, 20, 19, 20, 21, 19, 20, 16, 15, 16, 18, 17, 18, 18, 19, 20, 19, 20, 20, 18, 20, 15, 19, 18, 12, 16, 20, 19, 19, 18, 17, 17, 18, 19, 17, 16, 19, 21, 15, 20, 17, 17, 19, 19, 20, 18, 18, 19, 19, 19, 18, 18, 19, 19, 20, 19, 18, 15, 14, 21, 15, 15, 19, 18, 18, 20, 19, 19, 17, 15, 19, 16, 20, 19, 16, 16, 18, 20, 18, 19, 15, 19, 16, 15, 17, 18, 18, 18, 20, 18, 18, 18, 20, 20, 19, 16, 13, 12, 13, 14, 18, 9, 5, 17, 19, 19, 21, 19, 20, 20, 19, 18, 16, 13, 14, 20, 14, 15, 14, 11, 14, 20, 14, 16, 17, 7, 21, 13, 12, 9, 9, 11, 8, 8, 8, 9, 10, 17, 8, 19, 14, 11, 6, 5, 9, 7, 14, 15, 18, 14, 11, 11, 11, 10, 8, 10, 10, 9, 11, 19, 12, 11, 25, 26, 26, 25, 24, 26, 25, 21, 18, 6, 5, 5, 10, 14, 8, 1, 18, 18, 18, 20, 20, 20, 20, 19, 21, 20, 18, 21, 20, 20, 21, 21, 17, 18, 21, 20, 21, 19, 19, 20, 19, 21, 20, 21, 21, 21, 20, 20, 20, 21, 20, 19, 21, 20, 20, 20, 21, 20, 18, 18, 15, 22, 19, 22, 20, 21, 20, 21, 21, 19, 19, 20, 20, 19, 20, 20, 21, 20, 18, 17, 17, 13, 20, 18};

    //sao-lowCR&Sparse
    // static uint32_t options[] = {26, 25, 25, 25, 25, 24, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 24, 24, 24, 24, 25, 25, 25, 25, 24, 24, 24, 25, 25, 25, 26, 25, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 25, 25, 25, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 25, 26, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 26, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 25, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 25, 26, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 25, 26, 26, 25, 25, 25, 26, 25, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 25, 25, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 24, 25, 25, 25, 25, 25, 25, 25, 25, 25, 24, 25, 24, 25, 25, 24, 25, 25, 25, 25, 25, 26, 26, 26, 26, 25, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 25, 25, 25, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 25, 26, 26, 27, 17, 25, 25, 25, 25, 25, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25, 26, 25, 25, 25, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 24, 25, 26, 25, 25, 25, 25, 25, 25, 25, 25, 25, 25};

    static int remaining = sizeof(options) / sizeof(options[0]);

    if (!initialized) {
        srand((unsigned int)time(NULL));
        initialized = 1;
    }

    if (remaining == 0) {
        // 모든 요소가 한 번씩 사용되었으면 더 이상 선택할 수 없음
        return 0;  // 또는 다른 신호 값, 예외 처리 등
    }

    // 0 ~ remaining-1 범위에서 랜덤 인덱스 선택
    int idx = rand() % remaining;

    // 선택된 값을 저장
    uint32_t selected = options[idx];

    // 선택된 값을 리스트에서 제거: 마지막 값과 swap 후, 감소
    options[idx] = options[remaining - 1];
    remaining--;

    return selected;
}

static uint64_t zns_write( struct zns_ssd *zns, NvmeRequest *req, NvmeNamespace *ns)
{
    uint64_t lba = req->slba;
    uint32_t nlb = req->nlb;
    uint64_t secs_per_pg = LOGICAL_PAGE_SIZE/zns->lbasz;
    uint64_t start_lpn = lba / secs_per_pg;
    uint64_t end_lpn = (lba + nlb - 1) / secs_per_pg;
    uint64_t lpn;
    uint64_t sublat = 0, maxlat = 0;
    uint32_t size[4];
    NvmeZone *zone;
    zone = zns_get_zone_by_slba(ns, lba);
    int i;
    int wcidx = zns_get_wcidx(zns);
    // femu_log("[LOG]NUM_ZONES:%u \n",zns->cache.num_wc);
    // femu_log("lba:%lu lba_size:%u nlb:%u sec_per_pg:%lu wcidx:%d \n",lba,zns->lbasz,nlb,secs_per_pg,wcidx);
    
    if(wcidx==-1)
    {
        //need flush
        wcidx = 0;
        uint64_t t_used = zns->cache.write_cache[wcidx].used;
        for(i = 1;i < zns->cache.num_wc;i++)
        {
            if(zns->cache.write_cache[i].used==0)
            {
                t_used = 0;
                wcidx = i; //free wc！
                break;
            }
            if(zns->cache.write_cache[i].used > t_used)
            {
                t_used = zns->cache.write_cache[i].used;
                wcidx = i;
            }
        }
        if(t_used) maxlat = zns_wc_flush_compaction(zns,wcidx,USER_IO,req->stime,req);
        zns->cache.write_cache[wcidx].sblk = zns->active_zone;
    }

    for (lpn = start_lpn; lpn <= end_lpn; lpn++) {
        // femu_log("[LOG]start_lpn:\t%lu\t-->cur_lpn:%lu, end_lpn:%lu\n",start_lpn,lpn,end_lpn);
        //pthread_spin_lock(&zns->lock);
        // if (lpn==0 && zns->cache.write_cache[wcidx].used <2) {
        //     sublat = zns_wc_flush(zns,wcidx,USER_IO,req->stime,req,size);
        //     zone->d.wp+=1;
        // }
        // femu_log("[WW] lpn:\t%lu\t-->wc cache:%u, used:%u/%u\tis_comp:%u\tWP:%lu\n",lpn,(int)wcidx,(int)zns->cache.write_cache[wcidx].used,(int)zns->cache.write_cache[wcidx].cap,req->is_compress,zone->d.wp);
        zns->cache.write_cache[wcidx].lpns[zns->cache.write_cache[wcidx].used]=lpn;
        zns->cache.write_cache[wcidx].used += 8;
        //pthread_spin_unlock(&zns->lock);
        sublat += SRAM_WRITE_LATENCY_NS/secs_per_pg; //Simplified timing emulation
        maxlat = (sublat > maxlat) ? sublat : maxlat;
        // femu_log("[WC] lpn:\t%lu\t-->wc cache:%u, used:%u\tis_comp:%u\n",lpn,(int)wcidx,(int)zns->cache.write_cache[wcidx].used,req->is_compress);

        if (zns->cache.write_cache[wcidx].used % 32 == 0) { //1page write 이후
            // femu_log("[size INIT]\n");
            size[(lpn/4)%4] = get_random_size();
            // size[(lpn/4)%4] = 12;
            // femu_log("compressed size[%lu] updated\n",(lpn/4)%4);
            // femu_log("size[0]:%u\tsize[1]:%u\tsize[2]:%u\tsize[3]:%u\n",size[0],size[1],size[2],size[3]);
            if((lpn/4)%4==0) {
                zns->cache.write_cache[wcidx].min_comp_size=size[0];
                zns->cache.write_cache[wcidx].min_size_idx = 0;
            }
            zns->cache.write_cache[wcidx].avg_comp_size = (size[0]+size[1]+size[2]+size[3])/4;
            if (size[(lpn/4)%4]>zns->cache.write_cache[wcidx].max_comp_size) {
                zns->cache.write_cache[wcidx].max_comp_size = size[(lpn/4)%4];
                zns->cache.write_cache[wcidx].max_size_idx = (lpn/4)%4;
            }
             else if (size[(lpn/4)%4]<zns->cache.write_cache[wcidx].min_comp_size) {
                zns->cache.write_cache[wcidx].min_comp_size = size[(lpn/4)%4];
                zns->cache.write_cache[wcidx].min_size_idx = (lpn/4)%4;
            }
            // femu_log("average:%lu\tmax:%lu\tmin%lu\n",zns->cache.write_cache[wcidx].avg_comp_size,zns->cache.write_cache[wcidx].max_comp_size,zns->cache.write_cache[wcidx].min_comp_size);
        }

        if(zns->cache.write_cache[wcidx].used==zns->cache.write_cache[wcidx].cap) { 
            
            if (zns->cache.write_cache[wcidx].avg_comp_size<=8) {
                if (zns->cache.write_cache[wcidx].max_comp_size<=8) {
                    req->is_compress = HARD_COMPACTION;
                    zns->cache.write_cache[wcidx].comp_scheme=HARD_COMPACTION;
                }
                else if (zns->cache.write_cache[wcidx].max_comp_size+zns->cache.write_cache[wcidx].min_comp_size<=16) {
                    req->is_compress = HARD_REORDERING;
                    zns->cache.write_cache[wcidx].comp_scheme=HARD_REORDERING;
                }
            }            
            else if (zns->cache.write_cache[wcidx].avg_comp_size<=16) {
                if (zns->cache.write_cache[wcidx].max_comp_size<=16) {
                    req->is_compress = COMPACTION;
                    zns->cache.write_cache[wcidx].comp_scheme=COMPACTION;
                }
                else if (zns->cache.write_cache[wcidx].max_comp_size+zns->cache.write_cache[wcidx].min_comp_size<=32) {
                    req->is_compress = RE_ORDERING;
                    zns->cache.write_cache[wcidx].comp_scheme=RE_ORDERING;
                }
                else {
                    req->is_compress = NON_COMPRESS;
                    zns->cache.write_cache[wcidx].comp_scheme=NON_COMPRESS;
                }
            }
            else {
                req->is_compress = NON_COMPRESS;
                zns->cache.write_cache[wcidx].comp_scheme=NON_COMPRESS;
            }
            // femu_log("size[0]:%u\tsize[1]:%u\tsize[2]:%u\tsize[3]:%u\n",size[0],size[1],size[2],size[3]);
            // femu_log("average:%lu\tmax:%lu\tmin:%lu\n",zns->cache.write_cache[wcidx].avg_comp_size,zns->cache.write_cache[wcidx].max_comp_size,zns->cache.write_cache[wcidx].min_comp_size);
            // femu_log("comp_scheme:%u\n\n",zns->cache.write_cache[wcidx].comp_scheme);
            //femu_log("[LOG]start_lpn:\t%lu\t-->cur_lpn:%lu, end_lpn:%lu\n",start_lpn,lpn,end_lpn);
            //femu_log("[W] flush wc %d (%u/%u)\n",wcidx,(int)zns->cache.write_cache[wcidx].used,(int)zns->cache.write_cache[wcidx].cap);
            zns->cache.write_cache[wcidx].flush=true;
            //femu_log("flush:%d\n",zns->cache.write_cache[wcidx].flush);
            switch (req->is_compress) {
            case COMPACTION:
                femu_log("[COMPACTION INIT]\n");
                sublat = zns_wc_flush_compaction(zns,wcidx,USER_IO,req->stime,req);
                size[0]=0;size[1]=0;size[2]=0;size[3]=0;
                zone->d.wp+=64;
                zns->cache.write_cache[wcidx].flush=false;
                break;            
            case HARD_COMPACTION:
                femu_log("[HARD_COMPACTION INIT]\n");
                sublat = zns_wc_flush_compaction(zns,wcidx,USER_IO,req->stime,req);
                size[0]=0;size[1]=0;size[2]=0;size[3]=0;
                zone->d.wp+=32;
                zns->cache.write_cache[wcidx].flush=false;
                break;
            case HARD_REORDERING:
                // femu_log("size[0]:%u\tsize[1]:%u\tsize[2]:%u\tsize[3]:%u\n",size[0],size[1],size[2],size[3]);
                // femu_log("max_idx=%u\tmin_idx=%u\n",zns->cache.write_cache[wcidx].max_size_idx,zns->cache.write_cache[wcidx].min_size_idx);
                femu_log("[HARD_Re-Ordering INIT]\n");
                sublat = zns_wc_flush_reordering(zns,wcidx,USER_IO,req->stime,req,size);
                size[0]=0;size[1]=0;size[2]=0;size[3]=0;
                zone->d.wp+=32;
                zns->cache.write_cache[wcidx].flush=false;                
                //sublat = zns_wc_flush(zns,wcidx,USER_IO,req->stime,req);
                break;            
            case RE_ORDERING:
                // femu_log("size[0]:%u\tsize[1]:%u\tsize[2]:%u\tsize[3]:%u\n",size[0],size[1],size[2],size[3]);
                // femu_log("max_idx=%u\tmin_idx=%u\n",zns->cache.write_cache[wcidx].max_size_idx,zns->cache.write_cache[wcidx].min_size_idx);
                femu_log("[Re-Ordering INIT]\n");
                sublat = zns_wc_flush_reordering(zns,wcidx,USER_IO,req->stime,req,size);
                size[0]=0;size[1]=0;size[2]=0;size[3]=0;
                zone->d.wp+=64;
                zns->cache.write_cache[wcidx].flush=false;                
                //sublat = zns_wc_flush(zns,wcidx,USER_IO,req->stime,req);
                break;
            case NON_COMPRESS:
                sublat = zns_wc_flush(zns,wcidx,USER_IO,req->stime,req,size);
                size[0]=0;size[1]=0;size[2]=0;size[3]=0;
                zone->d.wp+=128;
                zns->cache.write_cache[wcidx].flush=false;                
                //sublat = zns_wc_flush(zns,wcidx,USER_IO,req->stime,req);
                break;
            default:
                // femu_log("sibal default\n");
                break;
            }
            //femu_log("[W] flush lat: %u\n", (int)sublat);
            maxlat = (sublat > maxlat) ? sublat : maxlat;
            sublat = 0;
            //femu_log("[WW] lpn:\t%lu\t-->wc cache:%u, used:%u\n",lpn,(int)wcidx,(int)zns->cache.write_cache[wcidx].used);
        }//flush 종료


    }
    return maxlat;
}

static void *ftl_thread(void *arg)
{
    FemuCtrl *n = (FemuCtrl *)arg;
    struct zns_ssd *zns = n->zns;
    NvmeRequest *req = NULL;
    NvmeNamespace *ns = &n->namespaces[0];
    uint64_t lat = 0;
    int rc;
    int i;
    pthread_spin_init(&zns->lock, PTHREAD_PROCESS_PRIVATE);
    while (!*(zns->dataplane_started_ptr)) {
        usleep(100000);
    }

    /* FIXME: not safe, to handle ->to_ftl and ->to_poller gracefully */
    zns->to_ftl = n->to_ftl;
    zns->to_poller = n->to_poller;

    while (1) {
        for (i = 1; i <= n->nr_pollers; i++) {
            if (!zns->to_ftl[i] || !femu_ring_count(zns->to_ftl[i]))
                continue;

            rc = femu_ring_dequeue(zns->to_ftl[i], (void *)&req, 1);
            if (rc != 1) {
                printf("FEMU: FTL to_ftl dequeue failed\n");
            }

            ftl_assert(req);
            switch (req->cmd.opcode) {
            case NVME_CMD_WRITE:
                lat = zns_write(zns, req, ns);
                break;
            case NVME_CMD_READ:
                lat = zns_read(zns, req);
                break;
            case NVME_CMD_DSM:
                lat = 0;
                break;
            default:
                //ftl_err("FTL received unkown request type, ERROR\n");
                ;
            }

            req->reqlat = lat;
            req->expire_time += lat;

            rc = femu_ring_enqueue(zns->to_poller[i], (void *)&req, 1);
            if (rc != 1) {
                ftl_err("FTL to_poller enqueue failed\n");
            }

        }
    }

    return NULL;
}




// static void zns_advance_write_pointer(struct zns_ssd *zns)
// {
//     struct write_pointer *wpp = &zns->wp;

//     check_addr(wpp->ch, zns->num_ch);
//     wpp->ch++;
//     if (wpp->ch == zns->num_ch) {
//         wpp->ch = 0;
//         check_addr(wpp->lun, zns->num_lun);
//         wpp->lun++;
//         /* in this case, we should go to next lun */
//         if (wpp->lun == zns->num_lun) {
//             wpp->lun = 0;
//         }
//     }
// }


// static uint64_t zns_wc_flush_comp(struct zns_ssd* zns, int wcidx, int type,uint64_t stime)
// {
//     int i,j,p,subpage;
//     struct ppa ppa;
//     struct ppa oldppa;
//     uint64_t lpn;
//     int flash_type = zns->flash_type;
//     uint64_t sublat = 0, maxlat = 0;

//     i = 0;
//     while(i < zns->cache.write_cache[wcidx].used)
//     {
//         for(p = 0;p<zns->num_plane;p++){
//             /* new write */
//             ppa = get_new_page(zns);
//             ppa.g.pl = p;
//             for(j = 0; j < flash_type ;j++)
//             {
//                 ppa.g.pg = get_blk(zns,&ppa)->page_wp;
//                 get_blk(zns,&ppa)->page_wp++;
//                 for(subpage = 0;subpage < ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE;subpage++)
//                 {
//                     if(i+subpage >= zns->cache.write_cache[wcidx].used)
//                     {
//                         //No need to write an invalid page
//                         break;
//                     }
//                     lpn = zns->cache.write_cache[wcidx].lpns[i+subpage];
//                     oldppa = get_maptbl_ent(zns, lpn);
//                     if (mapped_ppa(&oldppa)) {
//                         /* FIXME: Misao: update old page information*/
//                     }
//                     ppa.g.spg = subpage;
//                     /* update maptbl */
//                     set_maptbl_ent(zns, lpn, &ppa);
//                     //femu_log("[F] lpn:\t%lu\t-->ch:\t%u\tlun:\t%u\tpl:\t%u\tblk:\t%u\tpg:\t%u\tsubpg:\t%u\tlat\t%lu\n",lpn,ppa.g.ch,ppa.g.fc,ppa.g.pl,ppa.g.blk,ppa.g.pg,ppa.g.spg,sublat);
//                 }
//                 i+=ZNS_PAGE_SIZE/LOGICAL_PAGE_SIZE;
//             }
//             //FIXME Misao: identify padding page
//             if(ppa.g.V)
//             {
//                 struct nand_cmd swr;
//                 swr.type = type;
//                 swr.cmd = NAND_WRITE;
//                 swr.stime = stime;
//                 /* get latency statistics */
//                 //sublat += TLC_PROGRAM_LATENCY_NS;
//                 sublat = zns_advance_status(zns, &ppa, &swr);
//                 maxlat = (sublat > maxlat) ? sublat : maxlat;
//             }
//         }
//         /* need to advance the write pointer here */
//         zns_advance_write_pointer(zns);
//     }
//     zns->cache.write_cache[wcidx].used = 0;
//     return maxlat;
// }
