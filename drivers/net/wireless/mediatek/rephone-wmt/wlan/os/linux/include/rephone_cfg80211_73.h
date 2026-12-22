/* Linux 7.3 callback adaptation for the legacy single-link cfg80211 glue.
 * Build assessment only: no pointer casts and no claim of hardware validation.
 */
static int mtk73_add_key(struct wiphy *w, struct wireless_dev *d, int l,
 u8 k, enum nl80211_key_type type, const u8 *m, struct key_params *a)
{ if (!d || !d->netdev || l > 0) return -EOPNOTSUPP;
 if (type != NL80211_KEYTYPE_GROUP && type != NL80211_KEYTYPE_PAIRWISE)
 return -EOPNOTSUPP;
 return mtk_cfg_add_key(w,d->netdev,l,k,type == NL80211_KEYTYPE_PAIRWISE,m,a); }
static int mtk73_get_key(struct wiphy *w, struct wireless_dev *d, int l,
 u8 k, enum nl80211_key_type type, const u8 *m, void *c, void (*cb)(void *, struct key_params *))
{ if (!d || !d->netdev || l > 0) return -EOPNOTSUPP;
 if (type != NL80211_KEYTYPE_GROUP && type != NL80211_KEYTYPE_PAIRWISE)
 return -EOPNOTSUPP;
 return mtk_cfg_get_key(w,d->netdev,l,k,type == NL80211_KEYTYPE_PAIRWISE,m,c,cb); }
static int mtk73_del_key(struct wiphy *w, struct wireless_dev *d, int l,
 u8 k, enum nl80211_key_type type, const u8 *m)
{ if (!d || !d->netdev || l > 0) return -EOPNOTSUPP;
 if (type != NL80211_KEYTYPE_GROUP && type != NL80211_KEYTYPE_PAIRWISE)
 return -EOPNOTSUPP;
 return mtk_cfg_del_key(w,d->netdev,l,k,type == NL80211_KEYTYPE_PAIRWISE,m); }
static int mtk73_set_default_mgmt_key(struct wiphy *w, struct wireless_dev *d,
 int l, u8 k)
{ if (!d || !d->netdev || l > 0) return -EOPNOTSUPP;
 return mtk_cfg_set_default_mgmt_key(w,d->netdev,l,k); }
static int mtk73_get_station(struct wiphy *w, struct wireless_dev *d,
 const u8 *m, struct station_info *s)
{ if (!d || !d->netdev) return -EOPNOTSUPP;
 return mtk_cfg_get_station(w,d->netdev,m,s); }
#if CFG_SUPPORT_TDLS
static int mtk73_change_station(struct wiphy *w, struct wireless_dev *d,
 const u8 *m, struct station_parameters *s)
{ if (!d || !d->netdev) return -EOPNOTSUPP;
 return mtk_cfg_change_station(w,d->netdev,m,s); }
static int mtk73_add_station(struct wiphy *w, struct wireless_dev *d,
 const u8 *m, struct station_parameters *s)
{ if (!d || !d->netdev) return -EOPNOTSUPP;
 return mtk_cfg_add_station(w,d->netdev,m,s); }
#endif
static int mtk73_remain_on_channel(struct wiphy *w, struct wireless_dev *d,
 struct ieee80211_channel *ch, unsigned int ms, u64 cookie, const u8 *rx_addr)
{ if (rx_addr) return -EOPNOTSUPP;
 return mtk_cfg_remain_on_channel(w,d,ch,ms,&cookie); }
static int mtk73_mgmt_tx(struct wiphy *w, struct wireless_dev *d,
 struct cfg80211_mgmt_tx_params *p, u64 cookie)
{ return mtk_cfg_mgmt_tx(w,d,p,&cookie); }
#if (CFG_SUPPORT_DFS_MASTER == 1)
static int mtk73_start_radar_detection(struct wiphy *w, struct net_device *d,
 struct cfg80211_chan_def *ch, u32 ms, int link_id)
{ if (link_id > 0) return -EOPNOTSUPP;
 return mtk_cfg_start_radar_detection(w,d,ch,ms); }
#endif
#if (CFG_ENABLE_WIFI_DIRECT_CFG_80211 != 0)
static int mtk73_change_beacon(struct wiphy *wiphy, struct net_device *dev,
			       struct cfg80211_ap_update *params)
{
	if (params->fils_discovery.update ||
	    params->unsol_bcast_probe_resp.update ||
	    params->s1g_short_beacon.update || params->he_obss_pd.enable)
		return -EOPNOTSUPP;

	return mtk_cfg_change_beacon(wiphy, dev, &params->beacon);
}

static int mtk73_set_wiphy_params(struct wiphy *w, int radio, u32 changed)
{ if (radio > 0) return -EOPNOTSUPP;
 return mtk_cfg_set_wiphy_params(w,changed); }
static int mtk73_set_txpower(struct wiphy *w, struct wireless_dev *d,
 int radio_idx, enum nl80211_tx_power_setting t, int mbm)
{ if (radio_idx > 0) return -EOPNOTSUPP;
 return mtk_cfg_set_txpower(w,d,t,mbm); }
static int mtk73_get_txpower(struct wiphy *w, struct wireless_dev *d,
 int radio_idx, unsigned int link_id, int *dbm)
{ if (radio_idx > 0 || link_id) return -EOPNOTSUPP;
 return mtk_cfg_get_txpower(w,d,dbm); }
#endif

static int mtk73_del_station(struct wiphy *w, struct wireless_dev *d,
 struct station_del_parameters *p)
{ if (!d || !d->netdev) return -EOPNOTSUPP;
 return mtk_cfg_del_station(w,d->netdev,p); }
